package io.github.aitalra.gesturecine.crsf

/**
 * CRSF codec, the Kotlin twin of `src/crsf/protocol.py` and `src/crsf/trainer.py` (same formulas, same test
 * vectors: `src/crsf/test_vectors.json`, copied to `app/src/test/resources/crsf_test_vectors.json`).
 * Pure Kotlin, no Android API, nothing here opens a port. Sources (see the Python module docstrings):
 * TBS CRSF spec crsf.md, Betaflight rx/crsf.c, ExpressLRS crsf_protocol.h, EdgeTX pulses/crossfire.cpp and sbus.cpp,
 * ExpressLRS Backpack msptypes.h. Research: docs/research/phone_to_drone_link.md.
 *
 * Safety: this file only encodes. The safety layer (never arm, limits, watchdog, gates) is `src/crsf/link.py`
 * and has not been ported yet; do not drive a radio from the phone with this codec alone.
 */
object Crsf {
    const val SYNC_BYTE = 0xC8
    const val ADDRESS_BROADCAST = 0x00
    const val ADDRESS_FLIGHT_CONTROLLER = 0xC8
    const val ADDRESS_RADIO = 0xEA
    const val ADDRESS_RECEIVER = 0xEC
    const val ADDRESS_TX_MODULE = 0xEE

    const val FRAMETYPE_LINK_STATISTICS = 0x14
    const val FRAMETYPE_RC_CHANNELS_PACKED = 0x16
    const val FRAMETYPE_FLIGHT_MODE = 0x21
    const val FRAMETYPE_COMMAND = 0x32
    const val FRAMETYPE_RADIO_ID = 0x3A
    const val EXTENDED_FRAMETYPE_MIN = 0x28

    const val FRAME_SIZE_MAX = 64
    const val FRAME_LENGTH_MIN = 2
    const val FRAME_LENGTH_MAX = FRAME_SIZE_MAX - 2

    const val CHANNEL_COUNT = 16
    const val CHANNEL_BITS = 11
    const val RC_PAYLOAD_SIZE = 22
    const val TICKS_MIN = 172
    const val TICKS_MID = 992
    const val TICKS_MAX = 1811
    const val US_MIN = 988
    const val US_MID = 1500
    const val US_MAX = 2012
    const val LINK_STATISTICS_PAYLOAD_SIZE = 10
    const val RC_STATUS_ARMED = 0x01

    private fun table(poly: Int): IntArray = IntArray(256) { i ->
        var crc = i
        repeat(8) { crc = if (crc and 0x80 != 0) ((crc shl 1) xor poly) and 0xFF else (crc shl 1) and 0xFF }
        crc
    }

    private val CRC_D5 = table(0xD5)
    private val CRC_BA = table(0xBA)

    fun crc8D5(data: ByteArray, from: Int = 0, to: Int = data.size, init: Int = 0): Int {
        var crc = init
        for (i in from until to) crc = CRC_D5[(crc xor data[i].toInt()) and 0xFF]
        return crc
    }

    fun crc8BA(data: ByteArray, init: Int = 0): Int {
        var crc = init
        for (b in data) crc = CRC_BA[(crc xor b.toInt()) and 0xFF]
        return crc
    }

    /** µs → 11-bit value: the spec's US_TO_TICKS rounded to nearest, clamped to 988..2012 µs (1500 → 992, 988 → 173). */
    fun usToTicks(us: Double): Int {
        val u = us.coerceIn(US_MIN.toDouble(), US_MAX.toDouble())
        return Math.round(TICKS_MID + (u - US_MID) * 8.0 / 5.0).toInt().coerceIn(TICKS_MIN, TICKS_MAX)
    }

    fun ticksToUs(ticks: Int): Double = US_MID + (ticks - TICKS_MID) * 5.0 / 8.0

    /** What Betaflight's crsfReadRawRC returns for 0x16 (float32 like the flight controller). */
    fun ticksToUsBetaflight(ticks: Int): Float = 0.62477120195241f * ticks.toFloat() + 881f

    fun packChannels(ticks: IntArray): ByteArray {
        require(ticks.size == CHANNEL_COUNT) { "need exactly $CHANNEL_COUNT channels" }
        val out = ByteArray(RC_PAYLOAD_SIZE)
        var acc = 0L
        var bits = 0
        var pos = 0
        for (t in ticks) {
            require(t in 0..0x7FF) { "$t does not fit in 11 bits" }
            acc = acc or (t.toLong() shl bits)
            bits += CHANNEL_BITS
            while (bits >= 8) {
                out[pos++] = (acc and 0xFF).toByte()
                acc = acc ushr 8
                bits -= 8
            }
        }
        return out
    }

    fun unpackChannels(payload: ByteArray, offset: Int = 0): IntArray {
        require(payload.size - offset >= RC_PAYLOAD_SIZE) { "RC payload too short" }
        val out = IntArray(CHANNEL_COUNT)
        var acc = 0L
        var bits = 0
        var pos = offset
        for (i in 0 until CHANNEL_COUNT) {
            while (bits < CHANNEL_BITS) {
                acc = acc or ((payload[pos++].toLong() and 0xFF) shl bits)
                bits += 8
            }
            out[i] = (acc and 0x7FF).toInt()
            acc = acc ushr CHANNEL_BITS
            bits -= CHANNEL_BITS
        }
        return out
    }

    fun buildFrame(type: Int, payload: ByteArray = ByteArray(0), sync: Int = SYNC_BYTE): ByteArray {
        val length = payload.size + 2
        require(length in FRAME_LENGTH_MIN..FRAME_LENGTH_MAX) { "frame length $length out of range" }
        val out = ByteArray(length + 2)
        out[0] = sync.toByte()
        out[1] = length.toByte()
        out[2] = type.toByte()
        payload.copyInto(out, 3)
        out[out.size - 1] = crc8D5(out, 2, out.size - 1).toByte()
        return out
    }

    fun buildExtendedFrame(type: Int, dest: Int, origin: Int, payload: ByteArray = ByteArray(0),
                           sync: Int = SYNC_BYTE): ByteArray =
        buildFrame(type, byteArrayOf(dest.toByte(), origin.toByte()) + payload, sync)

    fun buildCommandFrame(dest: Int, origin: Int, commandId: Int, commandPayload: ByteArray = ByteArray(0)): ByteArray {
        val inner = byteArrayOf(commandId.toByte()) + commandPayload
        val cmdCrc = crc8BA(byteArrayOf(FRAMETYPE_COMMAND.toByte(), dest.toByte(), origin.toByte()) + inner)
        return buildExtendedFrame(FRAMETYPE_COMMAND, dest, origin, inner + byteArrayOf(cmdCrc.toByte()))
    }

    fun commandCrcOk(frame: Frame): Boolean {
        if (frame.type != FRAMETYPE_COMMAND || frame.dest == null || frame.origin == null || frame.payload.size < 2) return false
        val data = byteArrayOf(FRAMETYPE_COMMAND.toByte(), frame.dest.toByte(), frame.origin.toByte()) +
            frame.payload.copyOfRange(0, frame.payload.size - 1)
        return crc8BA(data) == (frame.payload.last().toInt() and 0xFF)
    }

    /** 16 µs values → a 0x16 frame; [status] adds the 23rd byte (EdgeTX/ELRS) and may never carry ARMED. */
    fun buildRcChannelsFrame(channelsUs: DoubleArray, status: Int? = null, sync: Int = SYNC_BYTE): ByteArray {
        require(channelsUs.size == CHANNEL_COUNT) { "need exactly $CHANNEL_COUNT channels" }
        var payload = packChannels(IntArray(CHANNEL_COUNT) { usToTicks(channelsUs[it]) })
        if (status != null) {
            require(status in 0..0xFF && status and RC_STATUS_ARMED == 0) { "status byte must not carry ARMED" }
            payload += byteArrayOf(status.toByte())
        }
        return buildFrame(FRAMETYPE_RC_CHANNELS_PACKED, payload, sync)
    }

    class Frame(val sync: Int, val type: Int, val payload: ByteArray, val dest: Int? = null, val origin: Int? = null) {
        fun toBytes(): ByteArray =
            if (dest != null && origin != null) buildExtendedFrame(type, dest, origin, payload, sync)
            else buildFrame(type, payload, sync)
    }

    class CrsfException(message: String) : IllegalArgumentException(message)

    private fun parseBody(sync: Int, body: ByteArray): Frame {
        val type = body[0].toInt() and 0xFF
        return if (type >= EXTENDED_FRAMETYPE_MIN && body.size >= 3)
            Frame(sync, type, body.copyOfRange(3, body.size), body[1].toInt() and 0xFF, body[2].toInt() and 0xFF)
        else Frame(sync, type, body.copyOfRange(1, body.size))
    }

    /** Exactly one frame → Frame; throws [CrsfException] on a bad length or CRC. */
    fun parseFrame(data: ByteArray): Frame {
        if (data.size < 4) throw CrsfException("frame too short")
        val length = data[1].toInt() and 0xFF
        if (length !in FRAME_LENGTH_MIN..FRAME_LENGTH_MAX) throw CrsfException("bad length byte $length")
        if (data.size != length + 2) throw CrsfException("length byte says ${length + 2} bytes, got ${data.size}")
        if (crc8D5(data, 2, data.size - 1) != (data.last().toInt() and 0xFF)) throw CrsfException("CRC mismatch")
        return parseBody(data[0].toInt() and 0xFF, data.copyOfRange(2, data.size - 1))
    }

    fun decodeRcChannels(frame: Frame): IntArray {
        if (frame.type != FRAMETYPE_RC_CHANNELS_PACKED) throw CrsfException("not an RC channels frame")
        return unpackChannels(frame.payload)
    }

    fun decodeFlightMode(frame: Frame): String {
        if (frame.type != FRAMETYPE_FLIGHT_MODE) throw CrsfException("not a flight mode frame")
        val end = frame.payload.indexOf(0.toByte()).let { if (it < 0) frame.payload.size else it }
        return String(frame.payload, 0, end, Charsets.US_ASCII)
    }

    data class LinkStatistics(
        val upRssiAnt1: Int, val upRssiAnt2: Int, val upLinkQuality: Int, val upSnr: Int, val activeAntenna: Int,
        val rfProfile: Int, val upRfPower: Int, val downRssi: Int, val downLinkQuality: Int, val downSnr: Int,
    ) {
        fun toPayload(): ByteArray {
            val signed = listOf(upSnr, downSnr)
            require(signed.all { it in -128..127 }) { "SNR out of range" }
            val unsigned = listOf(upRssiAnt1, upRssiAnt2, upLinkQuality, activeAntenna, rfProfile, upRfPower, downRssi, downLinkQuality)
            require(unsigned.all { it in 0..255 }) { "unsigned field out of range" }
            return byteArrayOf(upRssiAnt1.toByte(), upRssiAnt2.toByte(), upLinkQuality.toByte(), upSnr.toByte(),
                activeAntenna.toByte(), rfProfile.toByte(), upRfPower.toByte(), downRssi.toByte(),
                downLinkQuality.toByte(), downSnr.toByte())
        }

        fun toFrame(): ByteArray = buildFrame(FRAMETYPE_LINK_STATISTICS, toPayload())

        companion object {
            fun fromPayload(p: ByteArray): LinkStatistics {
                if (p.size < LINK_STATISTICS_PAYLOAD_SIZE) throw CrsfException("link statistics payload too short")
                fun u(i: Int) = p[i].toInt() and 0xFF
                return LinkStatistics(u(0), u(1), u(2), p[3].toInt(), u(4), u(5), u(6), u(7), u(8), p[9].toInt())
            }
        }
    }

    /**
     * Byte stream → frames with resynchronisation: a bad length or CRC drops one byte; an incomplete candidate is
     * skipped when a complete valid frame already sits later in the buffer (same rules as the Python parser).
     */
    class StreamParser {
        private val buf = ArrayList<Byte>()
        var frames = 0; private set
        var crcErrors = 0; private set
        var lengthErrors = 0; private set

        private fun at(i: Int) = buf[i].toInt() and 0xFF

        private fun completeAt(k: Int): Boolean {
            val len = at(k + 1)
            if (len !in FRAME_LENGTH_MIN..FRAME_LENGTH_MAX || k + len + 2 > buf.size) return false
            var crc = 0
            for (i in k + 2 until k + len + 1) crc = CRC_D5[(crc xor at(i)) and 0xFF]
            return crc == at(k + len + 1)
        }

        fun feed(data: ByteArray): List<Frame> {
            for (b in data) buf.add(b)
            val out = ArrayList<Frame>()
            while (buf.size >= 2) {
                val len = at(1)
                if (len !in FRAME_LENGTH_MIN..FRAME_LENGTH_MAX) { lengthErrors++; buf.removeAt(0); continue }
                val total = len + 2
                if (buf.size < total) {
                    val k = (1 until buf.size - 3).firstOrNull { completeAt(it) }
                    if (k == null) {
                        if (buf.size > 4 * FRAME_SIZE_MAX) { buf.removeAt(0); continue }
                        break
                    }
                    repeat(k) { buf.removeAt(0) }
                    continue
                }
                if (!completeAt(0)) { crcErrors++; buf.removeAt(0); continue }
                val bytes = ByteArray(total) { buf[it] }
                repeat(total) { buf.removeAt(0) }
                frames++
                out.add(parseBody(bytes[0].toInt() and 0xFF, bytes.copyOfRange(2, total - 1)))
            }
            return out
        }
    }

    // ------------------------------------------------------------------ trainer transports (src/crsf/trainer.py)
    const val SBUS_FRAME_SIZE = 25
    const val SBUS_FLAG_FRAME_LOST = 1 shl 2
    const val SBUS_FLAG_FAILSAFE = 1 shl 3
    const val MSP_ELRS_BACKPACK_SET_PTR = 0x0383

    /** EdgeTX trainer value for an 11-bit input: (v − 0x3E0) · 5 / 8 with C (truncating) division. */
    fun edgetxTrainerValue(ticks: Int): Int = ((ticks - TICKS_MID) * 5) / 8

    fun encodeSbus(ticks: IntArray, frameLost: Boolean = false, failsafe: Boolean = false): ByteArray {
        require(ticks.size <= CHANNEL_COUNT) { "at most 16 channels" }
        val all = IntArray(CHANNEL_COUNT) { if (it < ticks.size) ticks[it] else TICKS_MID }
        val flags = (if (frameLost) SBUS_FLAG_FRAME_LOST else 0) or (if (failsafe) SBUS_FLAG_FAILSAFE else 0)
        return byteArrayOf(0x0F) + packChannels(all) + byteArrayOf(flags.toByte(), 0x00)
    }

    fun decodeSbus(frame: ByteArray): IntArray {
        if (frame.size != SBUS_FRAME_SIZE || frame[0].toInt() != 0x0F || frame.last().toInt() != 0) throw CrsfException("not an SBUS frame")
        return unpackChannels(frame, 1)
    }

    /** MSPv2 request '$X<' 0x0383 with u16 little-endian CRSF values (ELRS Backpack trainer input). */
    fun encodeSetPtr(ticks: IntArray): ByteArray {
        require(ticks.size in 1..CHANNEL_COUNT) { "1..16 values" }
        require(ticks.all { it in TICKS_MIN..TICKS_MAX }) { "values must be 172..1811" }
        val payload = ByteArray(ticks.size * 2)
        ticks.forEachIndexed { i, t -> payload[2 * i] = (t and 0xFF).toByte(); payload[2 * i + 1] = (t shr 8).toByte() }
        val cmd = MSP_ELRS_BACKPACK_SET_PTR
        val body = byteArrayOf(0, (cmd and 0xFF).toByte(), (cmd shr 8).toByte(),
            (payload.size and 0xFF).toByte(), (payload.size shr 8).toByte()) + payload
        return byteArrayOf('$'.code.toByte(), 'X'.code.toByte(), '<'.code.toByte()) + body +
            byteArrayOf(crc8D5(body).toByte())
    }
}
