package io.github.aitalra.gesturecine.crsf

import org.json.JSONArray
import org.json.JSONObject
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test

/**
 * The same reference frames as src/tests/test_crsf.py (TBS spec examples, Betaflight rx_crsf_unittest.cc captures,
 * derived vectors). The resource is a copy of src/crsf/test_vectors.json; the Python test checks they are identical.
 */
class CrsfTest {
    private val vectors: JSONObject by lazy {
        val stream = javaClass.getResourceAsStream("/crsf_test_vectors.json") ?: error("crsf_test_vectors.json missing")
        JSONObject(stream.bufferedReader().readText())
    }

    private fun hex(s: String): ByteArray = ByteArray(s.length / 2) { s.substring(2 * it, 2 * it + 2).toInt(16).toByte() }

    private fun ints(a: JSONArray): IntArray = IntArray(a.length()) { a.getInt(it) }

    private fun each(key: String, block: (JSONObject) -> Unit) {
        val arr = vectors.getJSONArray(key)
        assertTrue("$key is empty", arr.length() > 0)
        for (i in 0 until arr.length()) block(arr.getJSONObject(i))
    }

    @Test
    fun crcTablesMatchSpecRows() {
        assertEquals(0xD5, Crsf.crc8D5(byteArrayOf(1)))
        assertEquals(0xF9, Crsf.crc8D5(byteArrayOf(0xFF.toByte())))
        assertEquals(0xBA, Crsf.crc8BA(byteArrayOf(1)))
        assertEquals(0x44, Crsf.crc8BA(byteArrayOf(0xFF.toByte())))
    }

    @Test
    fun commandFrames() = each("command_frames") { v ->
        val raw = hex(v.getString("hex"))
        val f = Crsf.parseFrame(raw)
        assertEquals(Crsf.FRAMETYPE_COMMAND, f.type)
        assertEquals(v.getInt("dest"), f.dest)
        assertEquals(v.getInt("origin"), f.origin)
        assertEquals(v.getInt("command_crc"), f.payload.last().toInt() and 0xFF)
        assertEquals(v.getInt("frame_crc"), raw.last().toInt() and 0xFF)
        assertTrue(Crsf.commandCrcOk(f))
        val built = Crsf.buildCommandFrame(v.getInt("dest"), v.getInt("origin"), v.getInt("command_id"),
            hex(v.getString("command_payload_hex")))
        assertArrayEquals(raw, built)
        assertArrayEquals(raw, f.toBytes())
    }

    @Test
    fun betaflightCapturedRcFrames() = each("rc_frames") { v ->
        val raw = hex(v.getString("hex"))
        val f = Crsf.parseFrame(raw)
        assertEquals(Crsf.ADDRESS_BROADCAST, f.sync)
        val ticks = Crsf.decodeRcChannels(f)
        assertArrayEquals(ints(v.getJSONArray("ticks_first4")), ticks.copyOfRange(0, 4))
        if (v.has("betaflight_us_first4_truncated")) {
            val us = IntArray(4) { Crsf.ticksToUsBetaflight(ticks[it]).toInt() }
            assertArrayEquals(ints(v.getJSONArray("betaflight_us_first4_truncated")), us)
        }
        assertArrayEquals(raw, Crsf.buildFrame(Crsf.FRAMETYPE_RC_CHANNELS_PACKED, Crsf.packChannels(ticks), Crsf.ADDRESS_BROADCAST))
    }

    @Test
    fun bitLayout() = each("rc_payloads") { v ->
        val payload = hex(v.getString("payload_hex"))
        val ticks = ints(v.getJSONArray("ticks"))
        assertArrayEquals(ticks, Crsf.unpackChannels(payload))
        assertArrayEquals(payload, Crsf.packChannels(ticks))
    }

    @Test
    fun linkStatistics() = each("link_statistics") { v ->
        val fields = v.getJSONObject("fields")
        val ls = Crsf.LinkStatistics(fields.getInt("up_rssi_ant1"), fields.getInt("up_rssi_ant2"),
            fields.getInt("up_link_quality"), fields.getInt("up_snr"), fields.getInt("active_antenna"),
            fields.getInt("rf_profile"), fields.getInt("up_rf_power"), fields.getInt("down_rssi"),
            fields.getInt("down_link_quality"), fields.getInt("down_snr"))
        val raw = hex(v.getString("hex"))
        assertArrayEquals(raw, ls.toFrame())
        assertEquals(ls, Crsf.LinkStatistics.fromPayload(Crsf.parseFrame(raw).payload))
    }

    @Test
    fun usFrames() = each("us_frames") { v ->
        val us = v.getJSONArray("channels_us").let { a -> DoubleArray(a.length()) { a.getDouble(it) } }
        assertArrayEquals(hex(v.getString("hex")), Crsf.buildRcChannelsFrame(us))
    }

    @Test
    fun usTicksReferencePoints() {
        assertEquals(992, Crsf.usToTicks(1500.0))
        assertEquals(173, Crsf.usToTicks(988.0))
        assertEquals(1811, Crsf.usToTicks(2012.0))
        assertEquals(173, Crsf.usToTicks(100.0))
        assertEquals(1500.0, Crsf.ticksToUs(992), 0.0)
        for (us in 988..2012) {
            assertTrue(Math.abs(Crsf.ticksToUsBetaflight(Crsf.usToTicks(us.toDouble())) - us) < 1.3f)
        }
    }

    @Test
    fun statusByteNeverArmed() {
        assertEquals(25, Crsf.buildRcChannelsFrame(DoubleArray(16) { 1500.0 }, status = 0)[1].toInt())
        try {
            Crsf.buildRcChannelsFrame(DoubleArray(16) { 1500.0 }, status = Crsf.RC_STATUS_ARMED)
            fail("ARMED status accepted")
        } catch (expected: IllegalArgumentException) {
        }
    }

    @Test
    fun flightMode() {
        val f = Crsf.parseFrame(Crsf.buildFrame(Crsf.FRAMETYPE_FLIGHT_MODE, "ANGL*".toByteArray() + byteArrayOf(0)))
        assertEquals("ANGL*", Crsf.decodeFlightMode(f))
    }

    @Test
    fun streamParserResyncs() {
        val a = Crsf.buildRcChannelsFrame(DoubleArray(16) { 1500.0 })
        val b = Crsf.buildRcChannelsFrame(DoubleArray(16) { 1600.0 })
        val c = hex(vectors.getJSONArray("command_frames").getJSONObject(0).getString("hex"))
        val bad = b.copyOf().also { it[10] = (it[10].toInt() xor 0x40).toByte() }
        val stream = byteArrayOf(0x55, 0xC8.toByte(), 0xFF.toByte()) + a + bad + c + byteArrayOf(0, 1) + b
        val p = Crsf.StreamParser()
        val out = ArrayList<Crsf.Frame>()
        var i = 0
        while (i < stream.size) {
            out += p.feed(stream.copyOfRange(i, minOf(i + 5, stream.size)))
            i += 5
        }
        assertEquals(3, out.size)
        assertArrayEquals(a, out[0].toBytes())
        assertArrayEquals(c, out[1].toBytes())
        assertArrayEquals(b, out[2].toBytes())
    }

    @Test
    fun badFramesRejected() {
        val raw = Crsf.buildRcChannelsFrame(DoubleArray(16) { 1500.0 })
        raw[raw.size - 1] = (raw.last().toInt() xor 1).toByte()
        try { Crsf.parseFrame(raw); fail("CRC error not detected") } catch (expected: Crsf.CrsfException) {}
        try { Crsf.buildFrame(0x7F, ByteArray(61)); fail("oversize frame built") } catch (expected: IllegalArgumentException) {}
        assertFalse(Crsf.commandCrcOk(Crsf.parseFrame(Crsf.buildFrame(Crsf.FRAMETYPE_COMMAND, byteArrayOf(1, 2, 3, 4)))))
    }

    @Test
    fun sbusFrames() = each("sbus_frames") { v ->
        val ticks = ints(v.getJSONArray("ticks"))
        val raw = hex(v.getString("hex"))
        val failsafe = v.optInt("flags", 0) and Crsf.SBUS_FLAG_FAILSAFE != 0
        assertArrayEquals(raw, Crsf.encodeSbus(if (failsafe) IntArray(0) else ticks.copyOfRange(0, 4), failsafe = failsafe))
        assertArrayEquals(ticks, Crsf.decodeSbus(raw))
        if (v.has("edgetx_trainer_values_first4")) {
            val exp = ints(v.getJSONArray("edgetx_trainer_values_first4"))
            assertArrayEquals(exp, IntArray(4) { Crsf.edgetxTrainerValue(ticks[it]) })
        }
    }

    @Test
    fun backpackSetPtr() = each("backpack_set_ptr") { v ->
        assertArrayEquals(hex(v.getString("hex")), Crsf.encodeSetPtr(ints(v.getJSONArray("ticks"))))
    }
}
