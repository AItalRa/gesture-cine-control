package io.github.aitalra.gesturecine

import android.util.Log
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.InetAddress
import java.net.InetSocketAddress
import java.net.SocketException
import java.net.SocketTimeoutException

/**
 * UDP to the laptop receiver (`python3 -m bench.receive`). [send] is called from the pipeline worker thread;
 * replies are read on a separate thread and handed to [onReply] together with the phone-clock round trip.
 *
 * Round trip = now - echo_sent_ms (the phone's own send time, echoed back), so no clock sync is needed.
 * The network share is the round trip minus the time the laptop spent on the frame (`laptop_ms`).
 */
class UdpLink(
    private val host: String,
    private val port: Int,
    private val clockMs: () -> Double,
    private val onReply: (LaptopReply, Double?) -> Unit,
) : AutoCloseable {

    private val socket = DatagramSocket()
    @Volatile private var target: InetSocketAddress? = null
    @Volatile private var closed = false
    @Volatile var sendErrors = 0L
        private set
    @Volatile var lastError: String? = null
        private set

    private val reader = Thread({ readLoop() }, "gcc-udp-reader").apply { isDaemon = true }

    init {
        socket.soTimeout = 500
        reader.start()
    }

    /** Blocking DNS/parse on the calling (worker) thread; retried on the next send if it fails. */
    private fun resolve(): InetSocketAddress? {
        target?.let { return it }
        return try {
            InetSocketAddress(InetAddress.getByName(host), port).also { target = it }
        } catch (e: Exception) {
            lastError = "cannot resolve $host: ${e.message}"
            null
        }
    }

    fun send(json: String): Boolean {
        if (closed) return false
        val addr = resolve() ?: return false
        val bytes = json.toByteArray(Charsets.UTF_8)
        return try {
            socket.send(DatagramPacket(bytes, bytes.size, addr))
            true
        } catch (e: Exception) {
            sendErrors++
            lastError = "send failed: ${e.message}"
            false
        }
    }

    private fun readLoop() {
        val buf = ByteArray(65535)
        while (!closed) {
            try {
                val packet = DatagramPacket(buf, buf.size)
                socket.receive(packet)
                val text = String(packet.data, packet.offset, packet.length, Charsets.UTF_8)
                val reply = LinkProtocol.parseReply(text) ?: continue
                val rtt = reply.echoSentMs?.let { clockMs() - it }
                onReply(reply, rtt)
            } catch (e: SocketTimeoutException) {
                // poll the closed flag
            } catch (e: SocketException) {
                if (!closed) Log.w(TAG, "socket error: ${e.message}")
                return
            } catch (e: Exception) {
                Log.w(TAG, "reply error: ${e.message}")
            }
        }
    }

    override fun close() {
        closed = true
        socket.close()
    }

    companion object {
        private const val TAG = "UdpLink"
    }
}
