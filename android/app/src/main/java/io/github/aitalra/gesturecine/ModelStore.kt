package io.github.aitalra.gesturecine

import java.io.File
import java.io.FileInputStream
import java.io.IOException
import java.net.HttpURLConnection
import java.net.URL
import java.security.MessageDigest
import java.util.zip.ZipFile

/**
 * MediaPipe Tasks models: the same official Google URLs, sizes and SHA-256 as `src/bench/models.py`.
 *
 * The files are downloaded once into the app's private storage and verified (size, SHA-256, a `.task` zip
 * archive with a `.tflite` inside). A file that does not match is deleted. If Google updates a model at the
 * same URL, verification fails on purpose: the pins have to be updated deliberately in both places.
 */
data class ModelSpec(val name: String, val url: String, val size: Long, val sha256: String) {
    val fileName: String get() = url.substringAfterLast('/')
}

object Models {
    private const val BASE = "https://storage.googleapis.com/mediapipe-models"

    val HAND = ModelSpec(
        "hand_landmarker",
        "$BASE/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task",
        7819105L, "fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1",
    )
    val POSE_LITE = ModelSpec(
        "pose_landmarker_lite",
        "$BASE/pose_landmarker/pose_landmarker_lite/float16/latest/pose_landmarker_lite.task",
        5777746L, "59929e1d1ee95287735ddd833b19cf4ac46d29bc7afddbbf6753c459690d574a",
    )
    val POSE_FULL = ModelSpec(
        "pose_landmarker_full",
        "$BASE/pose_landmarker/pose_landmarker_full/float16/latest/pose_landmarker_full.task",
        9398198L, "4eaa5eb7a98365221087693fcc286334cf0858e2eb6e15b506aa4a7ecdcec4ad",
    )

    fun pose(variant: String): ModelSpec = if (variant == "full") POSE_FULL else POSE_LITE
}

class ModelVerificationException(message: String) : IOException(message)

object ModelStore {

    fun sha256Hex(file: File): String {
        val md = MessageDigest.getInstance("SHA-256")
        FileInputStream(file).use { input ->
            val buf = ByteArray(1 shl 16)
            while (true) {
                val n = input.read(buf)
                if (n < 0) break
                md.update(buf, 0, n)
            }
        }
        return md.digest().joinToString("") { "%02x".format(it) }
    }

    fun isTaskArchive(file: File): Boolean = try {
        ZipFile(file).use { zip -> zip.entries().asSequence().any { it.name.endsWith(".tflite") } }
    } catch (e: IOException) {
        false
    }

    /** Throws [ModelVerificationException] if the file is not exactly the pinned model. */
    fun verify(file: File, spec: ModelSpec) {
        if (!file.isFile) throw ModelVerificationException("${spec.name}: file not found")
        val size = file.length()
        if (size != spec.size) {
            throw ModelVerificationException("${spec.name}: size $size, expected ${spec.size}")
        }
        val digest = sha256Hex(file)
        if (digest != spec.sha256) {
            throw ModelVerificationException("${spec.name}: sha256 $digest, expected ${spec.sha256}")
        }
        if (!isTaskArchive(file)) {
            throw ModelVerificationException("${spec.name}: not a MediaPipe .task archive (zip with .tflite)")
        }
    }

    fun isReady(dir: File, spec: ModelSpec): Boolean = try {
        verify(File(dir, spec.fileName), spec)
        true
    } catch (e: IOException) {
        false
    }

    /**
     * Returns the verified model file, downloading it if needed. Blocking: call it off the main thread.
     * [progress] receives (bytes so far, total).
     */
    fun ensure(dir: File, spec: ModelSpec, progress: (Long, Long) -> Unit = { _, _ -> }): File {
        dir.mkdirs()
        val dest = File(dir, spec.fileName)
        if (dest.isFile) {
            try {
                verify(dest, spec)
                return dest
            } catch (e: ModelVerificationException) {
                dest.delete()
            }
        }
        val tmp = File(dir, spec.fileName + ".part")
        try {
            download(spec.url, tmp, spec.size, progress)
            verify(tmp, spec)
            if (!tmp.renameTo(dest)) throw IOException("${spec.name}: could not move the downloaded file")
        } finally {
            if (tmp.exists()) tmp.delete()
        }
        return dest
    }

    private fun download(url: String, out: File, expected: Long, progress: (Long, Long) -> Unit) {
        val conn = URL(url).openConnection() as HttpURLConnection
        conn.connectTimeout = 15000
        conn.readTimeout = 30000
        conn.setRequestProperty("User-Agent", "gesture-cine-control-android/0.1")
        try {
            if (conn.responseCode != HttpURLConnection.HTTP_OK) {
                throw IOException("HTTP ${conn.responseCode} for $url")
            }
            conn.inputStream.use { input ->
                out.outputStream().use { output ->
                    val buf = ByteArray(1 shl 16)
                    var total = 0L
                    while (true) {
                        val n = input.read(buf)
                        if (n < 0) break
                        output.write(buf, 0, n)
                        total += n
                        if (total > expected + (1 shl 20)) throw IOException("download larger than expected")
                        progress(total, expected)
                    }
                }
            }
        } finally {
            conn.disconnect()
        }
    }
}
