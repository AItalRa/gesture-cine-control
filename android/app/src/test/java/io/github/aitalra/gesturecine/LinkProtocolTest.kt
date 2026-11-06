package io.github.aitalra.gesturecine

import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/** The JSON must be what `src/bench/receive.py` and `bench.landmarks.FrameRecord.from_json` expect. */
class LinkProtocolTest {

    private fun hand(label: String, x0: Float): HandLm =
        HandLm(label, 0.9731f, FloatArray(HAND_POINTS * 3) { i -> if (i % 3 == 0) x0 + i * 1e-3f else 0.25f })

    private fun pose(): PoseLm = PoseLm(FloatArray(POSE_POINTS * 5) { i -> if (i % 5 >= 3) 0.99f else 0.5f })

    @Test
    fun frameJsonHasTheBenchFields() {
        val lm = FrameLandmarks(listOf(hand("Left", 0.1f), hand("Right", 0.6f)), pose())
        val metrics = FrameMetrics(29.97, 24.0, 33.3, 15.0, 18.3, null, black = false, dropped = 5)
        val o = JSONObject(LinkProtocol.frameJson("abc\"d", 7, 42, 1.4004, 123.456, lm, metrics))
        assertEquals("frame", o.getString("type"))
        assertEquals("abc\"d", o.getString("session"))
        assertEquals(7L, o.getLong("seq"))
        assertEquals(42L, o.getLong("frame"))
        assertEquals(1.4004, o.getDouble("t_s"), 1e-9)
        assertEquals(123.456, o.getDouble("sent_ms"), 1e-9)
        val hands = o.getJSONArray("hands")
        assertEquals(2, hands.length())
        val h0 = hands.getJSONObject(0)
        assertEquals("Left", h0.getString("label"))
        assertEquals(0.9731, h0.getDouble("score"), 1e-4)
        assertEquals(HAND_POINTS, h0.getJSONArray("lm").length())
        assertEquals(3, h0.getJSONArray("lm").getJSONArray(0).length())
        assertEquals(0.1, h0.getJSONArray("lm").getJSONArray(0).getDouble(0), 1e-4)
        val p = o.getJSONObject("pose").getJSONArray("lm")
        assertEquals(POSE_POINTS, p.length())
        assertEquals(5, p.getJSONArray(0).length())
        val m = o.getJSONObject("metrics")
        assertEquals(29.97, m.getDouble("capture_fps"), 1e-9)
        assertTrue(m.isNull("rtt_ms"))
        assertFalse(m.getBoolean("black"))
        assertEquals(5L, m.getLong("dropped"))
    }

    @Test
    fun frameWithoutPoseOrHands() {
        val o = JSONObject(LinkProtocol.frameJson("s", 1, 1, 0.0, 0.0, FrameLandmarks(emptyList(), null), null))
        assertTrue(o.isNull("pose"))
        assertEquals(0, o.getJSONArray("hands").length())
        assertFalse(o.has("metrics"))
    }

    @Test
    fun nanBecomesZeroSoTheJsonStaysValid() {
        val bad = HandLm("Left", Float.NaN, FloatArray(HAND_POINTS * 3) { Float.POSITIVE_INFINITY })
        val o = JSONObject(LinkProtocol.frameJson("s", 1, 1, 0.0, 0.0, FrameLandmarks(listOf(bad), null), null))
        assertEquals(0.0, o.getJSONArray("hands").getJSONObject(0).getDouble("score"), 0.0)
    }

    @Test
    fun headerIsABenchHeader() {
        val extract = mapOf("backend" to "mediapipe-android", "hand_model" to mapOf("sha256" to "abc"), "x" to null)
        val o = JSONObject(LinkProtocol.headerJson("s1", "android-screen", 960, 432, null, extract))
        assertEquals("header", o.getString("type"))
        assertEquals("bench.landmarks/1", o.getString("schema"))
        assertEquals("gcc.link/1", o.getString("link"))
        assertEquals("s1", o.getString("session"))
        assertEquals(960, o.getJSONObject("source").getInt("width"))
        assertTrue(o.getJSONObject("source").isNull("fps"))
        assertEquals("abc", o.getJSONObject("extract").getJSONObject("hand_model").getString("sha256"))
        assertTrue(o.getJSONObject("extract").isNull("x"))
    }

    @Test
    fun parsesTheLaptopStateReply() {
        // produced by bench.receive.Receiver (src/bench/receive.py) after a raised left fist held for 3.5 s
        val text = "{\"type\":\"state\",\"link\":\"gcc.link/1\",\"session\":\"s1\",\"seq\":35,\"echo_sent_ms\":1000.5,\"laptop_ms\":0.8,\"t_s\":3.5,\"fsm_state\":\"COMMAND_READY\",\"fsm_timer\":0.0,\"sine_state\":\"IDLE\",\"land_state\":\"IDLE\",\"intent\":null,\"pose_present\":true,\"hands\":[\"left\"],\"left_fist\":true,\"last_gesture\":{\"name\":\"COMMAND_MODE\",\"t_s\":3.1,\"age_s\":0.4},\"last_command\":{\"text\":\"enter COMMAND mode (wait for a right-hand gesture)\",\"t_s\":3.1,\"age_s\":0.4}}"
        val r = LinkProtocol.parseReply(text)!!
        assertEquals("state", r.type)
        assertEquals(35L, r.seq)
        assertEquals(1000.5, r.echoSentMs!!, 1e-9)
        assertEquals(0.8, r.laptopMs!!, 1e-9)
        assertEquals("COMMAND_READY", r.fsmState)
        assertNull(r.intent)
        assertEquals("COMMAND_MODE", r.lastGesture)
        assertEquals("enter COMMAND mode (wait for a right-hand gesture)", r.lastCommand)
        assertEquals(0.4, r.lastCommandAgeS!!, 1e-9)
    }

    @Test
    fun parsesPongAndDropAndRejectsOthers() {
        assertEquals("pong", LinkProtocol.parseReply("""{"type":"pong","seq":3,"echo_sent_ms":5}""")!!.type)
        val d = LinkProtocol.parseReply("""{"type":"drop","seq":4,"reason":"late_or_duplicate_seq","echo_sent_ms":6}""")!!
        assertEquals("late_or_duplicate_seq", d.reason)
        assertNull(d.lastCommand)
        assertNull(LinkProtocol.parseReply("""{"type":"frame"}"""))
        assertNull(LinkProtocol.parseReply("not json"))
        assertNull(LinkProtocol.parseReply("[1,2]"))
    }

    @Test
    fun pingIsJson() {
        val o = JSONObject(LinkProtocol.pingJson("s", 9, 1.5))
        assertEquals("ping", o.getString("type"))
        assertEquals(9L, o.getLong("seq"))
    }
}
