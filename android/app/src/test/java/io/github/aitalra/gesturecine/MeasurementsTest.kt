package io.github.aitalra.gesturecine

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File
import java.util.zip.ZipEntry
import java.util.zip.ZipOutputStream

class MeasurementsTest {

    @Test
    fun fpsOverTheWindow() {
        val m = FpsMeter(windowNs = 1_000_000_000L)
        assertNull(m.fps(0))
        for (i in 0..30) m.tick(i * 33_333_333L)          // 30 fps for one second
        assertEquals(30.0, m.fps(1_000_000_000L)!!, 0.1)
        assertNull(m.fps(5_000_000_000L))                  // nothing for 4 s
    }

    @Test
    fun rollingQuantiles() {
        val s = RollingStat(capacity = 5)
        for (v in listOf(100.0, 1.0, 2.0, 3.0, 4.0, 5.0, Double.NaN)) s.add(v)
        assertEquals(5, s.count())                         // 100 fell out, NaN ignored
        assertEquals(3.0, s.median()!!, 0.0)
        assertEquals(5.0, s.max()!!, 0.0)
    }

    @Test
    fun blackFramesNeedToLastBeforeTheWarning() {
        val d = BlackFrameDetector(minBlackNs = 1_500_000_000L)
        assertFalse(d.update(0.5, 0.2, 0))
        assertFalse(d.update(0.5, 0.2, 1_000_000_000L))
        assertTrue(d.update(0.5, 0.2, 1_600_000_000L))
        assertFalse(d.update(90.0, 40.0, 1_700_000_000L))  // one normal frame clears it
        assertFalse(d.update(0.5, 0.2, 1_800_000_000L))
    }

    @Test
    fun darkButTexturedSceneIsNotBlack() {
        val d = BlackFrameDetector(minBlackNs = 0)
        assertFalse(d.update(6.0, 12.0, 0))                 // night scene with some detail
    }

    @Test
    fun lumaStatsOfSolidAndHalfFrames() {
        val w = 64
        val h = 36
        val black = IntArray(w * h) { 0xFF000000.toInt() }
        val (m0, s0) = BlackFrameDetector.lumaStats(black, w, h)
        assertEquals(0.0, m0, 1e-9)
        assertEquals(0.0, s0, 1e-9)
        val half = IntArray(w * h) { i -> if (i % w < w / 2) 0xFF000000.toInt() else 0xFFFFFFFF.toInt() }
        val (m1, s1) = BlackFrameDetector.lumaStats(half, w, h)
        assertEquals(127.5, m1, 1.0)
        assertEquals(127.5, s1, 1.0)
    }

    @Test
    fun captureSizeKeepsAspectAndEvenSides() {
        assertEquals(960 to 432, ScreenCaptureService.scaled(2400, 1080, 960))
        assertEquals(432 to 960, ScreenCaptureService.scaled(1080, 2400, 960))
        assertEquals(640 to 480, ScreenCaptureService.scaled(640, 480, 960))   // never upscaled
    }

    @Test
    fun modelVerificationRejectsWrongFiles() {
        val dir = kotlin.io.path.createTempDirectory("gcc-model").toFile()
        try {
            val f = File(dir, "m.task")
            ZipOutputStream(f.outputStream()).use { z ->
                z.putNextEntry(ZipEntry("model.tflite"))
                z.write(ByteArray(100) { 1 })
                z.closeEntry()
            }
            assertTrue(ModelStore.isTaskArchive(f))
            val ok = ModelSpec("m", "https://example.invalid/m.task", f.length(), ModelStore.sha256Hex(f))
            ModelStore.verify(f, ok)                            // no exception
            assertTrue(ModelStore.isReady(dir, ok))
            val wrongHash = ok.copy(sha256 = "0".repeat(64))
            assertFalse(ModelStore.isReady(dir, wrongHash))
            val wrongSize = ok.copy(size = ok.size + 1)
            assertFalse(ModelStore.isReady(dir, wrongSize))
            val notZip = File(dir, "n.task").apply { writeBytes(ByteArray(10)) }
            assertFalse(ModelStore.isTaskArchive(notZip))
        } finally {
            dir.deleteRecursively()
        }
    }

    @Test
    fun pinnedModelsMatchTheBench() {
        // the same pins as src/bench/models.py (also checked from Python: src/tests/test_phone_receiver.py)
        assertEquals("fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1", Models.HAND.sha256)
        assertEquals(7819105L, Models.HAND.size)
        assertEquals("pose_landmarker_lite.task", Models.pose("lite").fileName)
        assertEquals("pose_landmarker_full.task", Models.pose("full").fileName)
    }
}
