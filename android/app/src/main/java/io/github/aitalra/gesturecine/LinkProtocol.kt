package io.github.aitalra.gesturecine

import org.json.JSONObject
import java.util.Locale

/**
 * Wire protocol `gcc.link/1` (see `src/bench/receive.py`): one UTF-8 JSON object per UDP datagram.
 *
 * Phone -> laptop: `header` (the bench `bench.landmarks/1` header), `frame` (the bench frame record plus
 * `session`, `seq`, `sent_ms`, `metrics`), `ping`. Laptop -> phone: `state`, `pong`, `drop`, each echoing the
 * phone's `sent_ms` so the round trip is measured on the phone clock alone.
 */
const val LINK_VERSION = "gcc.link/1"
const val BENCH_SCHEMA = "bench.landmarks/1"
const val HAND_POINTS = 21
const val POSE_POINTS = 33

/** One hand as MediaPipe returned it: label is the raw handedness ("Left"/"Right"), lm is 21 x (x, y, z). */
class HandLm(val label: String, val score: Float, val lm: FloatArray) {
    init {
        require(lm.size == HAND_POINTS * 3) { "hand: expected ${HAND_POINTS * 3} values, got ${lm.size}" }
    }
}

/** The pose of the first person: 33 x (x, y, z, visibility, presence). */
class PoseLm(val lm: FloatArray) {
    init {
        require(lm.size == POSE_POINTS * 5) { "pose: expected ${POSE_POINTS * 5} values, got ${lm.size}" }
    }
}

class FrameLandmarks(val hands: List<HandLm>, val pose: PoseLm?)

/** Phone-side measurements sent along with each frame (shown on the laptop status line). */
data class FrameMetrics(
    val captureFps: Double?,
    val procFps: Double?,
    val inferMs: Double?,
    val handMs: Double?,
    val poseMs: Double?,
    val rttMs: Double?,
    val black: Boolean,
    val dropped: Long,
)

/** The laptop's answer to one frame. */
data class LaptopReply(
    val type: String,
    val session: String?,
    val seq: Long,
    val echoSentMs: Double?,
    val laptopMs: Double?,
    val fsmState: String?,
    val fsmTimer: Double?,
    val landState: String?,
    val intent: String?,
    val lastGesture: String?,
    val lastGestureAgeS: Double?,
    val lastCommand: String?,
    val lastCommandAgeS: Double?,
    val reason: String?,
)

object LinkProtocol {

    private fun num(sb: StringBuilder, v: Float, decimals: Int) {
        if (v.isNaN() || v.isInfinite()) {
            sb.append('0')
            return
        }
        sb.append(String.format(Locale.US, "%.${decimals}f", v))
    }

    private fun str(sb: StringBuilder, s: String) {
        sb.append('"')
        for (c in s) {
            when (c) {
                '"' -> sb.append("\\\"")
                '\\' -> sb.append("\\\\")
                '\n' -> sb.append("\\n")
                '\r' -> sb.append("\\r")
                '\t' -> sb.append("\\t")
                else -> if (c < ' ') sb.append(String.format(Locale.US, "\\u%04x", c.code)) else sb.append(c)
            }
        }
        sb.append('"')
    }

    private fun points(sb: StringBuilder, values: FloatArray, stride: Int, decimals: Int) {
        sb.append('[')
        var i = 0
        while (i < values.size) {
            if (i > 0) sb.append(',')
            sb.append('[')
            for (k in 0 until stride) {
                if (k > 0) sb.append(',')
                num(sb, values[i + k], decimals)
            }
            sb.append(']')
            i += stride
        }
        sb.append(']')
    }

    private fun optNum(sb: StringBuilder, key: String, v: Double?, decimals: Int = 2) {
        sb.append(',')
        str(sb, key)
        sb.append(':')
        if (v == null || v.isNaN() || v.isInfinite()) sb.append("null") else sb.append(String.format(Locale.US, "%.${decimals}f", v))
    }

    /** Coordinates with 4 decimals: 1e-4 of a 960 px frame is 0.1 px (the bench files use 5). */
    fun frameJson(
        session: String, seq: Long, frame: Long, tS: Double, sentMs: Double,
        lm: FrameLandmarks, metrics: FrameMetrics?,
    ): String {
        val sb = StringBuilder(4096)
        sb.append("{\"type\":\"frame\",\"session\":")
        str(sb, session)
        sb.append(",\"seq\":").append(seq)
        sb.append(",\"frame\":").append(frame)
        sb.append(",\"t_s\":").append(String.format(Locale.US, "%.6f", tS))
        sb.append(",\"sent_ms\":").append(String.format(Locale.US, "%.3f", sentMs))
        sb.append(",\"hands\":[")
        lm.hands.forEachIndexed { i, h ->
            if (i > 0) sb.append(',')
            sb.append("{\"label\":")
            str(sb, h.label)
            sb.append(",\"score\":")
            num(sb, h.score, 4)
            sb.append(",\"lm\":")
            points(sb, h.lm, 3, 4)
            sb.append('}')
        }
        sb.append("],\"pose\":")
        val pose = lm.pose
        if (pose == null) {
            sb.append("null")
        } else {
            sb.append("{\"lm\":")
            points(sb, pose.lm, 5, 4)
            sb.append('}')
        }
        if (metrics != null) {
            sb.append(",\"metrics\":{\"black\":").append(metrics.black)
            sb.append(",\"dropped\":").append(metrics.dropped)
            optNum(sb, "capture_fps", metrics.captureFps)
            optNum(sb, "proc_fps", metrics.procFps)
            optNum(sb, "infer_ms", metrics.inferMs)
            optNum(sb, "hand_ms", metrics.handMs)
            optNum(sb, "pose_ms", metrics.poseMs)
            optNum(sb, "rtt_ms", metrics.rttMs)
            sb.append('}')
        }
        sb.append('}')
        return sb.toString()
    }

    /** The bench header; `extract` describes how the landmarks were produced (no device identifiers). */
    fun headerJson(
        session: String, sourceName: String, width: Int, height: Int, fps: Double?,
        extract: Map<String, Any?>,
    ): String {
        val src = JSONObject()
        src.put("name", sourceName)
        src.put("fps", fps ?: JSONObject.NULL)
        src.put("width", width)
        src.put("height", height)
        src.put("frame_count", JSONObject.NULL)
        src.put("duration_s", JSONObject.NULL)
        val ex = JSONObject()
        for ((k, v) in extract) ex.put(k, toJson(v))
        val root = JSONObject()
        root.put("type", "header")
        root.put("schema", BENCH_SCHEMA)
        root.put("link", LINK_VERSION)
        root.put("session", session)
        root.put("source", src)
        root.put("extract", ex)
        root.put("camera", JSONObject())
        return root.toString()
    }

    private fun toJson(v: Any?): Any = when (v) {
        null -> JSONObject.NULL
        is Map<*, *> -> JSONObject().also { o -> for ((k, x) in v) o.put(k.toString(), toJson(x)) }
        else -> v
    }

    fun pingJson(session: String, seq: Long, sentMs: Double): String =
        "{\"type\":\"ping\",\"link\":\"$LINK_VERSION\",\"session\":${JSONObject.quote(session)},\"seq\":$seq," +
            "\"sent_ms\":${String.format(Locale.US, "%.3f", sentMs)}}"

    private fun JSONObject.optDoubleOrNull(key: String): Double? =
        if (!has(key) || isNull(key)) null else optDouble(key).takeIf { !it.isNaN() }

    private fun JSONObject.optStringOrNull(key: String): String? =
        if (!has(key) || isNull(key)) null else optString(key)

    /** Parses a laptop reply; null if the datagram is not one. */
    fun parseReply(text: String): LaptopReply? {
        val o = try {
            JSONObject(text)
        } catch (e: Exception) {
            return null
        }
        val type = o.optStringOrNull("type") ?: return null
        if (type != "state" && type != "pong" && type != "drop") return null
        val gesture = o.optJSONObject("last_gesture")
        val command = o.optJSONObject("last_command")
        return LaptopReply(
            type = type,
            session = o.optStringOrNull("session"),
            seq = o.optLong("seq", -1L),
            echoSentMs = o.optDoubleOrNull("echo_sent_ms"),
            laptopMs = o.optDoubleOrNull("laptop_ms"),
            fsmState = o.optStringOrNull("fsm_state"),
            fsmTimer = o.optDoubleOrNull("fsm_timer"),
            landState = o.optStringOrNull("land_state"),
            intent = o.optStringOrNull("intent"),
            lastGesture = gesture?.optStringOrNull("name"),
            lastGestureAgeS = gesture?.optDoubleOrNull("age_s"),
            lastCommand = command?.optStringOrNull("text"),
            lastCommandAgeS = command?.optDoubleOrNull("age_s"),
            reason = o.optStringOrNull("reason"),
        )
    }
}
