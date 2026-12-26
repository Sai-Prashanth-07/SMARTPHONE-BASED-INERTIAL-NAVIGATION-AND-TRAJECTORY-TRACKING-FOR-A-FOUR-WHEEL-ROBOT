
package com.example.robotnavigation

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import java.io.BufferedWriter
import java.io.File
import java.io.FileWriter
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.Executors

class SensorLogger(
    private val context: Context,
    private val onStatus: (String) -> Unit
) : SensorEventListener {

    private val sensorManager =
        context.getSystemService(Context.SENSOR_SERVICE) as SensorManager

    private val executor = Executors.newSingleThreadExecutor()

    private var accelWriter: BufferedWriter? = null
    private var gyroWriter: BufferedWriter? = null
    private var magWriter: BufferedWriter? = null

    private var isRecording = false

    var sessionDirectory: File? = null
        private set

    fun start(): Boolean {

        if (isRecording) return false

        val directory =
            context.getExternalFilesDir(null)
                ?: context.filesDir

        val sessionName = SimpleDateFormat(
            "yyyyMMdd_HHmmss",
            Locale.US
        ).format(Date())

        val session = File(
            directory,
            "navigation/session_$sessionName"
        )

        if (!session.mkdirs()) {
            onStatus("Could not create session folder")
            return false
        }

        try {
            accelWriter = createWriter(
                session,
                "accelerometer.csv",
                "timestamp_ns,ax_mps2,ay_mps2,az_mps2"
            )

            gyroWriter = createWriter(
                session,
                "gyroscope.csv",
                "timestamp_ns,gx_radps,gy_radps,gz_radps"
            )

            magWriter = createWriter(
                session,
                "magnetometer.csv",
                "timestamp_ns,mx_uT,my_uT,mz_uT"
            )

            sessionDirectory = session

            val sensors = listOf(
                Sensor.TYPE_ACCELEROMETER,
                Sensor.TYPE_GYROSCOPE,
                Sensor.TYPE_MAGNETIC_FIELD
            )

            val available = sensors.filter {
                sensorManager.getDefaultSensor(it) != null
            }

            if (available.isEmpty()) {
                closeWriters()
                onStatus("No sensors available")
                return false
            }

            isRecording = true

            available.forEach { type ->
                sensorManager.getDefaultSensor(type)?.let {
                    sensorManager.registerListener(
                        this,
                        it,
                        SensorManager.SENSOR_DELAY_GAME
                    )
                }
            }

            onStatus("Recording started")
            return true

        } catch (e: Exception) {
            sensorManager.unregisterListener(this)
            isRecording = false
            closeWriters()
            onStatus("Error: ${e.message}")
            return false
        }
    }

    private fun createWriter(
        directory: File,
        filename: String,
        header: String
    ): BufferedWriter {
        val writer = BufferedWriter(
            FileWriter(File(directory, filename), false)
        )

        writer.write(header)
        writer.newLine()
        return writer
    }

    override fun onSensorChanged(event: SensorEvent) {

        if (!isRecording) return

        val timestamp = event.timestamp
        val values = event.values.copyOf()
        val type = event.sensor.type

        executor.execute {

            val line = String.format(
                Locale.US,
                "%d,%.6f,%.6f,%.6f",
                timestamp,
                values[0],
                values[1],
                values[2]
            )

            when (type) {
                Sensor.TYPE_ACCELEROMETER ->
                    accelWriter?.let {
                        it.write(line)
                        it.newLine()
                    }

                Sensor.TYPE_GYROSCOPE ->
                    gyroWriter?.let {
                        it.write(line)
                        it.newLine()
                    }

                Sensor.TYPE_MAGNETIC_FIELD ->
                    magWriter?.let {
                        it.write(line)
                        it.newLine()
                    }
            }
        }
    }

    override fun onAccuracyChanged(
        sensor: Sensor?,
        accuracy: Int
    ) {
    }

    fun stop() {

        if (!isRecording) return

        isRecording = false
        sensorManager.unregisterListener(this)

        executor.execute {
            closeWriters()
            onStatus("Recording stopped")
        }
    }

    private fun closeWriters() {
        listOf(
            accelWriter,
            gyroWriter,
            magWriter
        ).forEach {
            try {
                it?.flush()
                it?.close()
            } catch (_: Exception) {
            }
        }

        accelWriter = null
        gyroWriter = null
        magWriter = null
    }
}
