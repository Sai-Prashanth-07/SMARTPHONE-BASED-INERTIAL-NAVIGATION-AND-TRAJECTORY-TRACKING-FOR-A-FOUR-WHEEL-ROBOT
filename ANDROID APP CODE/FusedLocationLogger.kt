
package com.example.robotnavigation

import android.Manifest
import android.annotation.SuppressLint
import android.content.Context
import android.content.pm.PackageManager
import android.location.Location
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import com.google.android.gms.location.*
import java.io.BufferedWriter
import java.io.File
import java.io.FileWriter
import java.util.Locale
import java.util.concurrent.Executors

class FusedLocationLogger(
    context: Context,
    private val outputFile: File,
    private val onLocation: (Location) -> Unit = {},
    private val onStatus: (String) -> Unit = {}
) {

    private val appContext = context.applicationContext
    private val fusedClient =
        LocationServices.getFusedLocationProviderClient(appContext)

    private val ioExecutor = Executors.newSingleThreadExecutor()
    private val mainHandler = Handler(Looper.getMainLooper())

    @Volatile
    private var writer: BufferedWriter? = null

    @Volatile
    private var stopping = false

    private var started = false

    private val locationRequest =
        LocationRequest.Builder(
            Priority.PRIORITY_HIGH_ACCURACY,
            500L
        )
            .setMinUpdateIntervalMillis(200L)
            .setMaxUpdateDelayMillis(0L)
            .setMinUpdateDistanceMeters(0f)
            .setWaitForAccurateLocation(false)
            .build()

    private val locationCallback = object : LocationCallback() {

        override fun onLocationResult(result: LocationResult) {

            if (stopping) return

            for (location in result.locations) {
                onLocation(location)
                ioExecutor.execute {
                    if (!stopping) {
                        writeLocation(location)
                    }
                }
            }
        }
    }

    private fun status(message: String) {
        mainHandler.post {
            onStatus(message)
        }
    }

    @SuppressLint("MissingPermission")
    fun start() {

        if (started) return

        if (appContext.checkSelfPermission(
                Manifest.permission.ACCESS_FINE_LOCATION
            ) != PackageManager.PERMISSION_GRANTED
        ) {
            status("Precise location permission required")
            return
        }

        started = true

        ioExecutor.execute {
            try {
                outputFile.parentFile?.mkdirs()

                writer = BufferedWriter(
                    FileWriter(outputFile, false)
                )

                writer?.write(
                    "unix_time_ms," +
                            "elapsed_realtime_ns," +
                            "age_ms," +
                            "latitude_deg," +
                            "longitude_deg," +
                            "altitude_m," +
                            "horizontal_accuracy_m," +
                            "speed_mps," +
                            "bearing_deg," +
                            "has_speed," +
                            "has_bearing," +
                            "provider\n"
                )

                writer?.flush()

            } catch (e: Exception) {
                status("CSV error: ${e.message}")
            }
        }

        fusedClient.requestLocationUpdates(
            locationRequest,
            locationCallback,
            Looper.getMainLooper()
        )
            .addOnSuccessListener {
                status("Fused location logging started")
            }
            .addOnFailureListener { exception ->
                status("Location error: ${exception.message}")
            }
    }

    private fun writeLocation(location: Location) {

        try {

            val elapsedNs = location.elapsedRealtimeNanos

            val ageMs = (
                    SystemClock.elapsedRealtimeNanos() - elapsedNs
                    ) / 1_000_000.0

            val row = String.format(
                Locale.US,

                "%d,%d,%.1f,%.8f,%.8f,%.2f,%.2f,%.3f,%.2f,%d,%d,%s\n",

                location.time,
                elapsedNs,
                ageMs,
                location.latitude,
                location.longitude,

                if (location.hasAltitude())
                    location.altitude else Double.NaN,

                if (location.hasAccuracy())
                    location.accuracy.toDouble() else Double.NaN,

                if (location.hasSpeed())
                    location.speed.toDouble() else Double.NaN,

                if (location.hasBearing())
                    location.bearing.toDouble() else Double.NaN,

                if (location.hasSpeed()) 1 else 0,
                if (location.hasBearing()) 1 else 0,

                location.provider ?: "unknown"
            )

            writer?.write(row)
            writer?.flush()

            status(
                "Fused location: %.6f, %.6f | Accuracy: %.1f m".format(
                    Locale.US,
                    location.latitude,
                    location.longitude,
                    if (location.hasAccuracy())
                        location.accuracy else -1f
                )
            )

        } catch (e: Exception) {
            status("Logging error: ${e.message}")
        }
    }

    fun stop() {

        if (!started || stopping) return

        stopping = true

        fusedClient.removeLocationUpdates(locationCallback)
            .addOnCompleteListener {

                ioExecutor.execute {

                    try {
                        writer?.flush()
                        writer?.close()
                        writer = null

                        status("Fused location logging stopped")

                    } catch (e: Exception) {
                        status("CSV closing error: ${e.message}")
                    } finally {
                        ioExecutor.shutdown()
                    }
                }
            }
    }
}
