package org.firstinspires.ftc.teamcode.autodog

import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration
import org.firstinspires.ftc.vision.VisionProcessor
import org.opencv.core.Core
import org.opencv.core.CvType
import org.opencv.core.Mat
import org.opencv.core.MatOfByte
import org.opencv.core.MatOfInt
import org.opencv.core.MatOfPoint
import org.opencv.core.MatOfPoint2f
import org.opencv.core.Point
import org.opencv.core.Scalar
import org.opencv.core.Size
import org.opencv.imgcodecs.Imgcodecs
import org.opencv.imgproc.Imgproc

/** A round colored blob in the camera image. u, v and radius are full-resolution pixels as the camera delivers them. */
class Blob(
    val u: Double,
    val v: Double,
    val radius: Double,
    val color: Char,
    val fill: Double,
    val area: Double,
    /** Several touching balls seen as one blob. u, v is its center of area. */
    val clump: Boolean = false,
) {
    /** Has a ball of its color right above or below it: in a FLOWER, not on the floor. See [Stacking]. */
    var stacked = false
}

/** An upright blob: balls on top of each other that merged. x, y is its top left corner. */
class Stack(val x: Double, val y: Double, val w: Double, val h: Double, val color: Char)

/**
 * Balls in a FLOWER stand on top of each other. Balls on the floor never look like that: one
 * behind another is only a few pixels higher in the image of a low camera, not a whole ball
 * higher. Port of `mark_stacked` in python/autodog/detect.py.
 */
object Stacking {
    /**
     * Radius of the other ball over this one's. Balls in a stack are the same distance away, so
     * the same size; of balls in a row on the floor the farther one is smaller.
     */
    const val SIZE_MIN = 0.85
    const val SIZE_MAX = 1.18
    /** In radii: how far to the side the other ball's center may be. */
    const val ASIDE = 0.7
    /** In radii: how far above or below. Touching balls are 2 apart. */
    const val APART_MIN = 1.3
    const val APART_MAX = 2.9
    /** A blob that is not round and this many times taller than wide is a stack of balls. */
    const val TALL = 1.6
    /** Radius of a ball over half the width of the stack it sits under or on. */
    const val STRIP_SIZE_MIN = 0.8
    const val STRIP_SIZE_MAX = 1.25
    /** In radii: from the end of the stack to the ball's center. */
    const val STRIP_GAP_MIN = -0.6
    const val STRIP_GAP_MAX = 2.0

    /** In radii to each side of the ball's center. */
    const val COLUMN_WIDTH = 0.8
    /** In radii above the center: the next ball up, and the one after. */
    val COLUMN_BANDS = arrayOf(doubleArrayOf(1.2, 3.0), doubleArrayOf(3.0, 5.0))
    /** Of each band that has the ball's color. */
    const val COLUMN_SHARE = 0.4

    /**
     * True if the ball's color fills a column two balls tall right above it: the foot of a stack.
     * The balls of a FLOWER are often hidden in part by its ribs, so they are neither round blobs
     * nor one tall blob, but their color is still there above the ball at the foot. [mask] is the
     * color's mask and u, v, r are in its pixels. Port of `column_above` in python/autodog/detect.py.
     */
    fun columnAbove(mask: Mat, u: Double, v: Double, r: Double): Boolean {
        val x0 = maxOf(0, (u - COLUMN_WIDTH * r).toInt())
        val x1 = minOf(mask.cols(), (u + COLUMN_WIDTH * r).toInt())
        for (band in COLUMN_BANDS) {
            val y0 = maxOf(0, (v - band[1] * r).toInt())
            val y1 = maxOf(0, (v - band[0] * r).toInt())
            if (y1 - y0 < 3 || x1 - x0 < 3) return false
            val window = mask.submat(y0, y1, x0, x1)
            val filled = Core.countNonZero(window)
            window.release()
            if (filled < COLUMN_SHARE * (y1 - y0) * (x1 - x0)) return false
        }
        return true
    }

    /**
     * [stacks] are upright blobs: the upper balls of a FLOWER often merge into one tall blob,
     * which is not a detection. The ball right under or on top of one is part of that stack.
     */
    fun mark(blobs: List<Blob>, stacks: List<Stack> = emptyList()) {
        for (a in blobs) {
            for (s in stacks) {
                val half = s.w / 2.0
                if (a.clump || a.color != s.color) continue
                val ratio = a.radius / half
                if (ratio < STRIP_SIZE_MIN || ratio > STRIP_SIZE_MAX) continue
                val gap = maxOf(a.v - (s.y + s.h), s.y - a.v) // past the lower end, or past the upper end
                if (Math.abs(a.u - (s.x + half)) <= ASIDE * maxOf(a.radius, half) &&
                    gap >= STRIP_GAP_MIN * a.radius && gap <= STRIP_GAP_MAX * a.radius) {
                    a.stacked = true
                }
            }
        }
        for (a in blobs) {
            for (b in blobs) {
                if (a === b || a.color != b.color || a.clump || b.clump) continue
                val r = maxOf(a.radius, b.radius)
                val ratio = b.radius / a.radius
                val dv = Math.abs(a.v - b.v)
                if (ratio in SIZE_MIN..SIZE_MAX && Math.abs(a.u - b.u) <= ASIDE * r &&
                    dv >= APART_MIN * r && dv <= APART_MAX * r) {
                    a.stacked = true
                    break
                }
            }
        }
    }
}

/**
 * Finds POLLEN (yellow) and NECTAR (red, blue) as round HSV blobs. Port of
 * BioBuzzAutoDog/python/autodog/detect.py. Thresholds come from AutoDogVision, so
 * they can be tuned live from Panels.
 *
 * Field tape and walls are also red and blue, so a blob must be round: its area
 * against its minimum enclosing circle rejects long strips. A blob must also have a
 * bright side (the PeakVMin values): a ball has a lit side even when half of it is in
 * shadow, and wood, floor tiles and dark cloth of the same hue do not.
 */
class BallDetector {
    /** The upright blobs of the last frame: stacks of balls, in full-resolution pixels. */
    val stacks = ArrayList<Stack>()
    private val small = Mat()
    private val hsv = Mat()
    private val mask = Mat()
    private val mask2 = Mat()
    private val hierarchy = Mat()
    // Reuse native buffers on the camera thread. Only clipped contours and hulls need JVM points.
    private val points = MatOfPoint2f()
    private val center = Point()
    private val radius = FloatArray(1)
    private val hullIndex = MatOfInt()
    private val hull = MatOfPoint()
    private var kernel: Mat? = null
    private var kernelPx = -1

    /** frame is the RGBA (or RGB) image a VisionProcessor receives. */
    fun detect(frame: Mat, v: AutoDogVision = AutoDogVision): List<Blob> {
        val shrink = v.shrink.coerceIn(1, 4)
        val src = if (shrink == 1) frame else small.also {
            Imgproc.resize(frame, it, Size(), 1.0 / shrink, 1.0 / shrink, Imgproc.INTER_AREA)
        }
        Imgproc.cvtColor(src, hsv, Imgproc.COLOR_RGB2HSV)
        if (v.openPx != kernelPx) {
            kernel?.release()
            kernel = if (v.openPx > 0) {
                Imgproc.getStructuringElement(Imgproc.MORPH_ELLIPSE, Size(v.openPx.toDouble(), v.openPx.toDouble()))
            } else {
                null
            }
            kernelPx = v.openPx
        }
        // Area limits are given for the full image; a shrunk image has shrink^2 fewer pixels.
        val minArea = v.minAreaPx / (shrink * shrink)
        val maxArea = v.maxAreaFraction * src.rows() * src.cols()
        val found = ArrayList<Blob>()
        stacks.clear()

        fun range(hLo: Int, hHi: Int, sMin: Int, vMin: Int, out: Mat) = Core.inRange(
            hsv, Scalar(hLo.toDouble(), sMin.toDouble(), vMin.toDouble()), Scalar(hHi.toDouble(), 255.0, 255.0), out)

        fun collect(color: Char, peakVMin: Int) {
            kernel?.let { Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_OPEN, it) }
            val contours = ArrayList<MatOfPoint>()
            Imgproc.findContours(mask, contours, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE)
            for (contour in contours) {
                val area = Imgproc.contourArea(contour)
                if (area > minArea && area < maxArea) {
                    contour.convertTo(points, CvType.CV_32F)
                    Imgproc.minEnclosingCircle(points, center, radius)
                    var u = center.x
                    var w = center.y
                    var r = radius[0].toDouble()
                    var fill = if (r > 0) area / (Math.PI * r * r) else 0.0
                    val bounds = Imgproc.boundingRect(contour)
                    val edge = CutBall.EDGE_PX
                    if (v.fitCutBalls && (bounds.x <= edge || bounds.y <= edge ||
                        bounds.x + bounds.width >= mask.cols() - edge || bounds.y + bounds.height >= mask.rows() - edge)) {
                        // Cut off by the image edge: the circle of its outline, judged against the part in view.
                        val all = contour.toArray()
                        val whole = CutBall.fit(
                            DoubleArray(all.size) { all[it].x }, DoubleArray(all.size) { all[it].y },
                            mask.cols(), mask.rows(), r)
                        if (whole != null) {
                            val seen = CutBall.areaInView(whole[0], whole[1], whole[2], mask.cols(), mask.rows())
                            if (seen > 0 && area / seen >= v.minFill) {
                                u = whole[0]
                                w = whole[1]
                                r = whole[2]
                                fill = minOf(1.0, area / seen)
                            }
                        }
                    }
                    // Balls that touch merge into one blob that is not round. It is kept as one
                    // detection at its center if it is big, solid and not a long strip (tape).
                    val clump = fill < v.minFill
                    var keep = !clump
                    // Taller than wide: balls on top of each other that merged into one blob.
                    var upright = false
                    if (clump) {
                        val box = bounds
                        upright = box.height >= Stacking.TALL * box.width
                        if (upright && area >= v.clumpMinAreaPx / (shrink * shrink)) {
                            val k = shrink.toDouble()
                            stacks.add(Stack(box.x * k, box.y * k, box.width * k, box.height * k, color))
                        }
                    }
                    if (clump && v.clumpColors.contains(color) && area >= v.clumpMinAreaPx / (shrink * shrink)) {
                        val box = Imgproc.minAreaRect(points).size
                        val short = minOf(box.width, box.height)
                        val long = maxOf(box.width, box.height)
                        Imgproc.convexHull(contour, hullIndex)
                        val all = contour.toArray()
                        val indices = hullIndex.toArray()
                        hull.fromArray(*Array(indices.size) { all[indices[it]] })
                        val hullArea = Imgproc.contourArea(hull)
                        if (short > 0 && long / short <= v.clumpMaxAspect && hullArea > 0 &&
                            area / hullArea >= v.clumpMinSolidity) {
                            val m = Imgproc.moments(contour)
                            u = m.m10 / m.m00
                            w = m.m01 / m.m00
                            r = Math.sqrt(area / Math.PI)
                            keep = true
                        }
                    }
                    if (keep && (peakVMin <= 0 || peakV(bounds) >= peakVMin)) {
                        found.add(Blob(
                            FrameMath.fullResolution(u, shrink), FrameMath.fullResolution(w, shrink),
                            r * shrink, color, fill, area * shrink * shrink, clump).also {
                                it.stacked = upright || (!clump && Stacking.columnAbove(mask, u, w, r))
                            })
                    }
                }
                contour.release()
            }
        }

        range(v.yellowHMin, v.yellowHMax, v.yellowSMin, v.yellowVMin, mask)
        if (v.yellowSatHMin < v.yellowHMin) {
            // POLLEN in strong light: more orange, and far more saturated than wood of that hue.
            range(v.yellowSatHMin, v.yellowHMin - 1, v.yellowSatSMin, v.yellowVMin, mask2)
            Core.bitwise_or(mask, mask2, mask)
        }
        collect(TrackerConfig.POLLEN, v.yellowPeakVMin)
        // red wraps around H = 0
        range(0, v.redHLowMax, v.redSMin, v.redVMin, mask)
        range(v.redHHighMin, 180, v.redSMin, v.redVMin, mask2)
        Core.bitwise_or(mask, mask2, mask)
        collect(TrackerConfig.RED_NECTAR, v.redPeakVMin)
        range(v.blueHMin, v.blueHMax, v.blueSMin, v.blueVMin, mask)
        collect(TrackerConfig.BLUE_NECTAR, v.bluePeakVMin)
        Stacking.mark(found, stacks)
        return found
    }

    private var hsvBytes = ByteArray(0)
    private var maskBytes = ByteArray(0)
    private val histogram = IntArray(256)

    /**
     * The 90th percentile of V over the mask pixels in the contour's bounding box, with
     * the linear interpolation of numpy.percentile, as detect.py computes it.
     */
    private fun peakV(box: org.opencv.core.Rect): Double {
        val n = box.width * box.height
        if (hsvBytes.size < 3 * n) hsvBytes = ByteArray(3 * n)
        if (maskBytes.size < n) maskBytes = ByteArray(n)
        val hsvBox = hsv.submat(box)
        val maskBox = mask.submat(box)
        hsvBox.get(0, 0, hsvBytes)
        maskBox.get(0, 0, maskBytes)
        hsvBox.release()
        maskBox.release()
        histogram.fill(0)
        var count = 0
        for (i in 0 until n) {
            if (maskBytes[i].toInt() != 0) {
                histogram[hsvBytes[3 * i + 2].toInt() and 0xFF]++
                count++
            }
        }
        if (count == 0) return 0.0
        val rank = 0.9 * (count - 1)
        val lowIndex = rank.toInt()
        var low = -1
        var high = -1
        var seen = 0
        for (value in 0..255) {
            seen += histogram[value]
            if (low < 0 && seen > lowIndex) low = value
            if (seen > lowIndex + 1 || (seen > lowIndex && lowIndex + 1 >= count)) {
                high = value
                break
            }
        }
        return low + (rank - lowIndex) * (high - low)
    }
}

/** What the camera thread hands the OpMode loop for one frame. */
class FrameBalls(
    val seq: Long,
    /** Capture time (s, System.nanoTime clock). */
    val t: Double,
    val stampUsed: Boolean,
    /** Capture to end of detection (s). */
    val latencyS: Double,
    val processMs: Double,
    /** Ball centers in the upright image, which is what the intrinsics describe. */
    val detections: List<PixelDetection>,
    val blobs: List<Blob>,
    /** The camera frame as a JPEG, on the frames picked for the test stream; null on the others. */
    val jpeg: ByteArray? = null,
)

/**
 * VisionPortal processor for the ball camera. It runs the detector on the camera
 * thread and publishes the newest frame's detections in `latest`. The OpMode loop
 * reads that and runs the tracker, so the tracker itself stays single threaded.
 */
class BallVisionProcessor : VisionProcessor {
    private val detector = BallDetector()
    private var seq = 0L
    // Made on first use: only the Driver Station preview draws, and unit tests have no Paint.
    private val paint by lazy {
        Paint().apply {
            style = Paint.Style.STROKE
            isAntiAlias = true
        }
    }

    @Volatile var latest: FrameBalls? = null
        private set

    /** Seconds between the frames encoded as JPEG for the test stream; 0 encodes none. */
    @Volatile var jpegEveryS = 0.0
    @Volatile var jpegQuality = 80
    private val jpegSchedule = FrameMath.JpegSchedule()
    private val options = MatOfInt()
    private val bgr = Mat()
    private val encoded = MatOfByte()

    private fun jpegOf(frame: Mat, now: Long): ByteArray? {
        val quality = jpegSchedule.qualityAt(now, jpegEveryS, jpegQuality) ?: return null
        Imgproc.cvtColor(frame, bgr, if (frame.channels() == 4) Imgproc.COLOR_RGBA2BGR else Imgproc.COLOR_RGB2BGR)
        options.fromArray(Imgcodecs.IMWRITE_JPEG_QUALITY, quality)
        return if (Imgcodecs.imencode(".jpg", bgr, encoded, options)) encoded.toArray() else null
    }
    @Volatile var width = 0
        private set
    @Volatile var height = 0
        private set

    override fun init(width: Int, height: Int, calibration: CameraCalibration?) {
        this.width = width
        this.height = height
    }

    override fun processFrame(frame: Mat, captureTimeNanos: Long): Any? {
        val start = System.nanoTime()
        val time = FrameMath.frameTime(start, captureTimeNanos, AutoDogTuning.captureLatencyS)
        // Balls stacked in a FLOWER are not handed on: not to the tracker, the stream or the telemetry.
        val found = detector.detect(frame)
        val w = frame.cols()
        val h = frame.rows()
        val upsideDown = AutoDogTuning.camUpsideDown
        val dropStacked = AutoDogVision.dropStacked
        val blobs = ArrayList<Blob>(found.size)
        val detections = ArrayList<PixelDetection>(found.size)
        for (blob in found) {
            if (dropStacked && blob.stacked) continue
            blobs.add(blob)
            val u = if (upsideDown) w - 1 - blob.u else blob.u
            val v = if (upsideDown) h - 1 - blob.v else blob.v
            detections.add(PixelDetection(u, v, blob.color, blob.radius))
        }
        val end = System.nanoTime()
        // Encoded after the timing, so that the stream does not change the latency it reports.
        val balls = FrameBalls(
            ++seq, time.t, time.stampUsed, end / 1e9 - time.t, (end - start) / 1e6, detections, blobs,
            jpegOf(frame, end))
        latest = balls
        return balls
    }

    /** Circles each detected ball on the Driver Station camera stream. */
    override fun onDrawFrame(
        canvas: Canvas,
        onscreenWidth: Int,
        onscreenHeight: Int,
        scaleBmpPxToCanvasPx: Float,
        scaleCanvasDensity: Float,
        userContext: Any?,
    ) {
        val balls = userContext as? FrameBalls ?: return
        paint.strokeWidth = 3 * scaleCanvasDensity
        for (b in balls.blobs) {
            paint.color = when (b.color) {
                TrackerConfig.POLLEN -> Color.YELLOW
                TrackerConfig.RED_NECTAR -> Color.RED
                else -> Color.CYAN
            }
            canvas.drawCircle(
                b.u.toFloat() * scaleBmpPxToCanvasPx, b.v.toFloat() * scaleBmpPxToCanvasPx,
                (b.radius.toFloat() + 2f) * scaleBmpPxToCanvasPx, paint)
        }
    }
}
