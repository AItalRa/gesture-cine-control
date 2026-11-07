package io.github.aitalra.gesturecine

import org.junit.Test
import java.io.File

/**
 * Writes one header and one frame exactly as the app sends them to build/link-samples/, so the Python receiver
 * can be checked against the real Kotlin output (see src/tests/test_phone_receiver.py, ANDROID_* fixtures).
 */
class SampleWriterTest {
    @Test
    fun writeSamples() {
        val dir = File("build/link-samples").apply { mkdirs() }
        val hand = HandLm("Left", 0.97f, FloatArray(HAND_POINTS * 3) { i -> 0.3f + (i % 3) * 0.01f + (i / 3) * 0.002f })
        val pose = PoseLm(FloatArray(POSE_POINTS * 5) { i -> if (i % 5 >= 3) 0.98f else 0.4f + (i / 5) * 0.005f })
        val metrics = FrameMetrics(29.9, 25.1, 31.0, 14.0, 17.0, 9.5, black = false, dropped = 3)
        File(dir, "frame.json").writeText(
            LinkProtocol.frameJson("a1b2c3d4", 1, 0, 0.033, 40.0, FrameLandmarks(listOf(hand), pose), metrics),
        )
        File(dir, "header.json").writeText(
            LinkProtocol.headerJson(
                "a1b2c3d4", "android-screen", 768, 432, null,
                mapOf(
                    "backend" to "mediapipe-android",
                    "crop" to CropFractions(0.1, 0.0, 0.1, 0.0).toMap("auto"),
                    "captured_width" to 960, "captured_height" to 432,
                ),
            ),
        )
    }
}
