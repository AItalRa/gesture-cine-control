package io.github.aitalra.gesturecine

import android.content.Context
import android.graphics.Bitmap
import com.google.mediapipe.framework.image.BitmapImageBuilder
import com.google.mediapipe.tasks.components.containers.NormalizedLandmark
import com.google.mediapipe.tasks.core.BaseOptions
import com.google.mediapipe.tasks.vision.core.RunningMode
import com.google.mediapipe.tasks.vision.handlandmarker.HandLandmarker
import com.google.mediapipe.tasks.vision.handlandmarker.HandLandmarkerResult
import com.google.mediapipe.tasks.vision.poselandmarker.PoseLandmarker
import com.google.mediapipe.tasks.vision.poselandmarker.PoseLandmarkerResult
import java.io.File
import java.io.RandomAccessFile
import java.nio.MappedByteBuffer
import java.nio.channels.FileChannel

/** Result of one frame plus the time each model took (ms, wall clock on the phone). */
class Detection(val landmarks: FrameLandmarks, val handMs: Double, val poseMs: Double)

/**
 * HandLandmarker + PoseLandmarker in VIDEO mode (synchronous `detectForVideo`, CPU), the same models and
 * default confidences (0.5) as the bench `MediaPipeLandmarkers`. Not thread-safe: use from one worker thread.
 */
class Landmarkers(context: Context, handModel: File, poseModel: File, numHands: Int = 2) : AutoCloseable {

    private val hand: HandLandmarker
    private val pose: PoseLandmarker
    private var lastTs = -1L

    init {
        val handOpts = HandLandmarker.HandLandmarkerOptions.builder()
            .setBaseOptions(BaseOptions.builder().setModelAssetBuffer(map(handModel)).build())
            .setRunningMode(RunningMode.VIDEO)
            .setNumHands(numHands)
            .setMinHandDetectionConfidence(0.5f)
            .setMinHandPresenceConfidence(0.5f)
            .setMinTrackingConfidence(0.5f)
            .build()
        hand = HandLandmarker.createFromOptions(context, handOpts)
        val poseOpts = PoseLandmarker.PoseLandmarkerOptions.builder()
            .setBaseOptions(BaseOptions.builder().setModelAssetBuffer(map(poseModel)).build())
            .setRunningMode(RunningMode.VIDEO)
            .setNumPoses(1)
            .setMinPoseDetectionConfidence(0.5f)
            .setMinPosePresenceConfidence(0.5f)
            .setMinTrackingConfidence(0.5f)
            .setOutputSegmentationMasks(false)
            .build()
        pose = PoseLandmarker.createFromOptions(context, poseOpts)
    }

    /** [tMs] must increase; equal or older timestamps are bumped by 1 ms (MediaPipe VIDEO mode requirement). */
    fun detect(bitmap: Bitmap, tMs: Long): Detection {
        val ts = if (tMs > lastTs) tMs else lastTs + 1
        lastTs = ts
        val image = BitmapImageBuilder(bitmap).build()
        try {
            val t0 = System.nanoTime()
            val poseResult = pose.detectForVideo(image, ts)
            val t1 = System.nanoTime()
            val handResult = hand.detectForVideo(image, ts)
            val t2 = System.nanoTime()
            return Detection(
                FrameLandmarks(hands(handResult), firstPose(poseResult)),
                handMs = (t2 - t1) / 1e6, poseMs = (t1 - t0) / 1e6,
            )
        } finally {
            image.close()
        }
    }

    override fun close() {
        hand.close()
        pose.close()
    }

    companion object {
        private fun map(file: File): MappedByteBuffer =
            RandomAccessFile(file, "r").use { raf -> raf.channel.map(FileChannel.MapMode.READ_ONLY, 0, raf.length()) }

        fun hands(result: HandLandmarkerResult?): List<HandLm> {
            if (result == null) return emptyList()
            val all = result.landmarks()
            val handedness = result.handedness()
            val out = ArrayList<HandLm>(all.size)
            for (i in all.indices) {
                val pts = all[i]
                if (pts.size != HAND_POINTS) continue
                val lm = FloatArray(HAND_POINTS * 3)
                for (p in 0 until HAND_POINTS) {
                    lm[p * 3] = pts[p].x()
                    lm[p * 3 + 1] = pts[p].y()
                    lm[p * 3 + 2] = pts[p].z()
                }
                var label = "unknown"
                var score = 1f
                if (i < handedness.size && handedness[i].isNotEmpty()) {
                    val top = handedness[i].maxByOrNull { it.score() }!!
                    label = top.categoryName() ?: top.displayName() ?: "unknown"
                    score = top.score()
                }
                out.add(HandLm(label, score, lm))
            }
            return out
        }

        fun firstPose(result: PoseLandmarkerResult?): PoseLm? {
            val poses = result?.landmarks() ?: return null
            if (poses.isEmpty() || poses[0].size != POSE_POINTS) return null
            val pts: List<NormalizedLandmark> = poses[0]
            val lm = FloatArray(POSE_POINTS * 5)
            for (p in 0 until POSE_POINTS) {
                val l = pts[p]
                lm[p * 5] = l.x()
                lm[p * 5 + 1] = l.y()
                lm[p * 5 + 2] = l.z()
                lm[p * 5 + 3] = l.visibility().orElse(1f)
                lm[p * 5 + 4] = l.presence().orElse(1f)
            }
            return PoseLm(lm)
        }
    }
}
