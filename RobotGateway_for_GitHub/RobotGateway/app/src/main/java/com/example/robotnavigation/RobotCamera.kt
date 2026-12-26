package com.example.robotnavigation

import android.graphics.Bitmap
import android.graphics.Matrix
import android.os.SystemClock
import android.util.Size
import androidx.activity.ComponentActivity
import androidx.camera.core.CameraSelector
import androidx.camera.core.ImageAnalysis
import androidx.camera.core.ImageProxy
import androidx.camera.core.resolutionselector.ResolutionSelector
import androidx.camera.core.resolutionselector.ResolutionStrategy
import androidx.camera.lifecycle.ProcessCameraProvider
import androidx.core.content.ContextCompat
import java.io.ByteArrayOutputStream
import java.util.Locale
import java.util.concurrent.Executors

class RobotCamera(
    private val activity: ComponentActivity,
    private val onStatus: (String) -> Unit
) {

    private val executor =
        Executors.newSingleThreadExecutor()

    private var cameraProvider: ProcessCameraProvider? = null
    private var analysisUseCase: ImageAnalysis? = null

    @Volatile
    private var closed = false

    private var starting = false

    private var frontCamera = false

    private val frameLock = Any()

    @Volatile
    private var generation = 0

    @Volatile
    var latestJpeg: ByteArray? = null
        private set

    // Initialize the HTTP streaming server
    private val mjpegServer = MjpegServer(

        port = 8080,

        frameProvider = { latestJpeg },

        onCameraSwitch = { useFrontCamera ->

            activity.runOnUiThread {

                switchCamera(useFrontCamera)
            }
        }
    )

    // Start camera acquisition
    fun start() {

        if (
            closed ||
            starting ||
            cameraProvider != null
        ) return

        starting = true

        onStatus("Initializing camera...")

        val future =
            ProcessCameraProvider.getInstance(activity)

        future.addListener({

            if (closed) return@addListener

            try {

                val provider = future.get()

                cameraProvider = provider

                bindCamera(false)

                mjpegServer.start()

            } catch (e: Exception) {

                cameraProvider = null

                onStatus(
                    "Camera error: ${e.message}"
                )

            } finally {

                starting = false
            }

        }, ContextCompat.getMainExecutor(activity))
    }

    // Select and bind the required camera
    private fun bindCamera(useFrontCamera: Boolean) {

        val provider = cameraProvider ?: return

        val selector = if (useFrontCamera) {

            CameraSelector.DEFAULT_FRONT_CAMERA

        } else {

            CameraSelector.DEFAULT_BACK_CAMERA
        }

        val cameraName = if (useFrontCamera) {

            "Front"

        } else {

            "Rear"
        }

        if (!provider.hasCamera(selector)) {

            throw IllegalStateException(
                "$cameraName camera unavailable"
            )
        }

        // Invalidate frames from the previous camera
        val currentGeneration = synchronized(frameLock) {

            generation++

            latestJpeg = null

            generation
        }

        // Release the previous camera
        analysisUseCase?.let {

            it.clearAnalyzer()

            provider.unbind(it)
        }

        analysisUseCase = null

        // Configure image resolution
        val resolutionSelector =
            ResolutionSelector.Builder()

                .setResolutionStrategy(

                    ResolutionStrategy(

                        Size(640, 480),

                        ResolutionStrategy
                            .FALLBACK_RULE_CLOSEST_LOWER_THEN_HIGHER
                    )
                )

                .build()

        val analysis = ImageAnalysis.Builder()

            .setResolutionSelector(resolutionSelector)

            .setBackpressureStrategy(
                ImageAnalysis.STRATEGY_KEEP_ONLY_LATEST
            )

            .build()

        var frameCount = 0
        var totalFrames = 0L
        var encodedFrames = 0L

        var lastTime = SystemClock.elapsedRealtime()
        var lastEncodingTime = 0L

        analysis.setAnalyzer(executor) { image ->

            try {

                if (
                    !closed &&
                    generation == currentGeneration
                ) {

                    frameCount++

                    totalFrames++

                    val now =
                        SystemClock.elapsedRealtime()

                    // Limit JPEG encoding to 10 FPS
                    if (now - lastEncodingTime >= 100) {

                        val jpeg =
                            convertToJpeg(image)

                        synchronized(frameLock) {

                            if (
                                !closed &&
                                generation == currentGeneration
                            ) {

                                latestJpeg = jpeg

                                encodedFrames++
                            }
                        }

                        lastEncodingTime = now
                    }

                    val elapsed = now - lastTime

                    if (elapsed >= 1000) {

                        val fps =
                            frameCount * 1000.0 / elapsed

                        val jpegSize =
                            (latestJpeg?.size ?: 0) / 1024.0

                        val status = String.format(

                            Locale.US,

                            """
                            %s camera active
                            Resolution: %dx%d
                            Acquisition FPS: %.1f
                            Total frames: %d
                            Encoded frames: %d
                            JPEG size: %.2f KB
                            """.trimIndent(),

                            cameraName,

                            image.width,
                            image.height,

                            fps,

                            totalFrames,
                            encodedFrames,

                            jpegSize
                        )

                        activity.runOnUiThread {

                            if (
                                !closed &&
                                generation == currentGeneration
                            ) {

                                onStatus(status)
                            }
                        }

                        frameCount = 0

                        lastTime = now
                    }
                }

            } catch (e: Exception) {

                android.util.Log.e(

                    "RobotCamera",

                    "JPEG encoding failed",

                    e
                )

            } finally {

                image.close()
            }
        }

        try {

            provider.bindToLifecycle(

                activity,

                selector,

                analysis
            )

        } catch (e: Exception) {

            analysis.clearAnalyzer()

            throw e
        }

        analysisUseCase = analysis

        frontCamera = useFrontCamera

        onStatus("$cameraName camera started")
    }

    // Switch camera without affecting INS processing
    private fun switchCamera(useFrontCamera: Boolean) {

        if (
            closed ||
            cameraProvider == null ||
            starting
        ) return

        if (
            frontCamera == useFrontCamera &&
            analysisUseCase != null
        ) return

        val previousCamera = frontCamera

        onStatus("Switching camera...")

        try {

            bindCamera(useFrontCamera)

        } catch (e: Exception) {

            onStatus(
                "Camera switch failed: ${e.message}"
            )

            // Restore the previous camera if switching fails
            if (analysisUseCase == null) {

                try {

                    bindCamera(previousCamera)

                } catch (restoreError: Exception) {

                    onStatus(
                        "Camera restore failed: ${restoreError.message}"
                    )
                }
            }
        }
    }

    // Convert camera frames to JPEG
    private fun convertToJpeg(
        image: ImageProxy
    ): ByteArray {

        val originalBitmap =
            image.toBitmap()

        var resizedBitmap = originalBitmap

        var rotatedBitmap = originalBitmap

        try {

            val maxDimension = 640

            val longestSide = maxOf(

                originalBitmap.width,

                originalBitmap.height
            )

            if (longestSide > maxDimension) {

                val scale =
                    maxDimension.toFloat() / longestSide

                val newWidth =
                    (originalBitmap.width * scale)
                        .toInt().coerceAtLeast(1)

                val newHeight =
                    (originalBitmap.height * scale)
                        .toInt().coerceAtLeast(1)

                resizedBitmap =
                    Bitmap.createScaledBitmap(

                        originalBitmap,

                        newWidth,
                        newHeight,

                        true
                    )
            }

            // Correct image orientation
            val matrix = Matrix().apply {

                postRotate(

                    image.imageInfo
                        .rotationDegrees.toFloat()
                )
            }

            rotatedBitmap = Bitmap.createBitmap(

                resizedBitmap,

                0,
                0,

                resizedBitmap.width,
                resizedBitmap.height,

                matrix,

                true
            )

            return ByteArrayOutputStream().use { output ->

                check(
                    rotatedBitmap.compress(

                        Bitmap.CompressFormat.JPEG,

                        60,

                        output
                    )
                ) {
                    "JPEG compression failed"
                }

                output.toByteArray()
            }

        } finally {

            if (
                rotatedBitmap !== originalBitmap &&
                rotatedBitmap !== resizedBitmap
            ) {

                rotatedBitmap.recycle()
            }

            if (resizedBitmap !== originalBitmap) {

                resizedBitmap.recycle()
            }

            originalBitmap.recycle()
        }
    }

    // Release all camera resources
    fun close() {

        if (closed) return

        synchronized(frameLock) {

            closed = true

            generation++

            latestJpeg = null
        }

        mjpegServer.stop()

        analysisUseCase?.let {

            it.clearAnalyzer()

            cameraProvider?.unbind(it)
        }

        analysisUseCase = null

        cameraProvider = null

        executor.shutdown()
    }
}