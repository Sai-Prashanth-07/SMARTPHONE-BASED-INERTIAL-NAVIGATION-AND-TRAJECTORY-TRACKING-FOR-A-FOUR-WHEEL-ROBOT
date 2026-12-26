
package com.example.robotnavigation

import android.Manifest
import android.content.Context
import android.content.pm.PackageManager
import android.location.GnssMeasurementsEvent
import android.location.GnssStatus
import android.location.GnssMeasurement
import android.location.GnssClock
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import java.io.BufferedWriter
import java.io.File
import java.io.FileWriter
import java.util.Locale
import java.util.concurrent.Executors

class GnssLogger(
    private val context: Context,
    private val onLocation: (Location) -> Unit = {},
    private val onStatus: (String) -> Unit
) : LocationListener {

    private val locationManager =
        context.getSystemService(Context.LOCATION_SERVICE)
                as LocationManager

    private val executor = Executors.newSingleThreadExecutor()

    private var locationWriter: BufferedWriter? = null
    private var rawWriter: BufferedWriter? = null
    private var statusWriter: BufferedWriter? = null

    @Volatile private var isRecording = false
    private var rawCallbackRegistered = false
    private var gnssStatusCallbackRegistered = false

    private val mainHandler = Handler(Looper.getMainLooper())

    // ---------------- LOCATION LISTENER ----------------

    override fun onLocationChanged(location: Location) {

        if (!isRecording) return

        onLocation(location)
        val timestamp = location.elapsedRealtimeNanos

        val verticalAccuracy =
            if (Build.VERSION.SDK_INT >= 26 &&
                location.hasVerticalAccuracy()) {
                location.verticalAccuracyMeters.toString()
            } else ""

        val speed =
            if (location.hasSpeed()) {
                location.speed.toString()
            } else ""

        val bearing =
            if (location.hasBearing()) {
                location.bearing.toString()
            } else ""

        val line = listOf(
            timestamp.toString(),
            location.latitude.toString(),
            location.longitude.toString(),
            location.altitude.toString(),
            location.accuracy.toString(),
            verticalAccuracy,
            speed,
            bearing
        ).joinToString(",")

        executor.execute {
            locationWriter?.let {
                it.write(line)
                it.newLine()
            }
        }
    }

    override fun onProviderEnabled(provider: String) {
        logStatus("provider_enabled_$provider")
        onStatus("GPS provider enabled")
    }

    override fun onProviderDisabled(provider: String) {
        logStatus("provider_disabled_$provider")
        onStatus("GPS provider disabled")
    }

    @Deprecated("Deprecated by Android")
    override fun onStatusChanged(
        provider: String?,
        status: Int,
        extras: Bundle?
    ) {
    }

    private fun logStatus(event: String, satellites: Int = -1, used: Int = -1, meanCn0: Double = Double.NaN) {
        if (!isRecording) return
        val now = SystemClock.elapsedRealtimeNanos()
        val safeEvent = event.replace("\"", "'")
        val row = String.format(
            Locale.US, "%d,\"%s\",%b,%d,%d,%.2f",
            now, safeEvent,
            try { locationManager.isProviderEnabled(LocationManager.GPS_PROVIDER) } catch (_: Exception) { false },
            satellites, used, meanCn0
        )
        executor.execute {
            try {
                statusWriter?.let { it.write(row); it.newLine(); it.flush() }
            } catch (_: Exception) { }
        }
    }

    // Android's satellite status tells us whether the phone sees satellites,
    // even when no position fix has been produced yet.
    private val gnssStatusCallback = object : GnssStatus.Callback() {
        override fun onSatelliteStatusChanged(status: GnssStatus) {
            if (!isRecording) return
            var used = 0
            var cn0Sum = 0.0
            var cn0Count = 0
            for (i in 0 until status.satelliteCount) {
                if (status.usedInFix(i)) used++
                val cn0 = status.getCn0DbHz(i).toDouble()
                if (cn0.isFinite() && cn0 > 0.0) { cn0Sum += cn0; cn0Count++ }
            }
            logStatus("satellite_status", status.satelliteCount, used,
                if (cn0Count > 0) cn0Sum / cn0Count else Double.NaN)
            onStatus("GNSS satellites: ${status.satelliteCount}, used in fix: $used")
        }
    }

    // ---------------- RAW GNSS CALLBACK ----------------

    private val gnssCallback =
        object : GnssMeasurementsEvent.Callback() {

            override fun onGnssMeasurementsReceived(
                event: GnssMeasurementsEvent
            ) {

                if (!isRecording) return

                val eventTimestamp =
                    SystemClock.elapsedRealtimeNanos()

                val clock = event.clock

                for (measurement in event.measurements) {

                    val line = createRawGnssRow(
                        eventTimestamp,
                        clock,
                        measurement
                    )

                    executor.execute {
                        rawWriter?.let {
                            it.write(line)
                            it.newLine()
                        }
                    }
                }
            }

            override fun onStatusChanged(status: Int) {
                logStatus("raw_measurements_status_$status")
                onStatus("Raw GNSS measurement status: $status")
            }
        }

    // ---------------- RAW CSV ROW CREATION ----------------

    private fun createRawGnssRow(
        eventTimestamp: Long,
        clock: GnssClock,
        m: GnssMeasurement
    ): String {

        val carrierFrequency =
            if (m.hasCarrierFrequencyHz()) {
                m.carrierFrequencyHz.toString()
            } else ""

        val carrierPhase =
            if (m.hasCarrierPhase()) {
                m.carrierPhase.toString()
            } else ""

        val carrierPhaseUncertainty =
            if (m.hasCarrierPhaseUncertainty()) {
                m.carrierPhaseUncertainty.toString()
            } else ""

        val carrierCycles =
            if (m.hasCarrierCycles()) {
                m.carrierCycles.toString()
            } else ""

        val snr =
            if (Build.VERSION.SDK_INT >= 29) {
                m.snrInDb.toString()
            } else ""

        val values = listOf(
            eventTimestamp.toString(),
            clock.timeNanos.toString(),
            clock.fullBiasNanos.toString(),
            clock.biasNanos.toString(),
            clock.biasUncertaintyNanos.toString(),
            clock.driftNanosPerSecond.toString(),
            clock.driftUncertaintyNanosPerSecond.toString(),
            clock.hardwareClockDiscontinuityCount.toString(),
            m.svid.toString(),
            m.constellationType.toString(),
            m.timeOffsetNanos.toString(),
            m.state.toString(),
            m.receivedSvTimeNanos.toString(),
            m.receivedSvTimeUncertaintyNanos.toString(),
            m.cn0DbHz.toString(),
            m.pseudorangeRateMetersPerSecond.toString(),
            m.pseudorangeRateUncertaintyMetersPerSecond.toString(),
            m.accumulatedDeltaRangeState.toString(),
            m.accumulatedDeltaRangeMeters.toString(),
            m.accumulatedDeltaRangeUncertaintyMeters.toString(),
            carrierFrequency,
            carrierCycles,
            carrierPhase,
            carrierPhaseUncertainty,
            m.multipathIndicator.toString(),
            snr
        )

        return values.joinToString(",")
    }

    // ---------------- START GNSS RECORDING ----------------

    fun start(directory: File): Boolean {

        if (isRecording) return false

        if (context.checkSelfPermission(
                Manifest.permission.ACCESS_FINE_LOCATION
            ) != PackageManager.PERMISSION_GRANTED
        ) {
            onStatus("Fine location permission missing")
            return false
        }

        try {

            locationWriter = createWriter(
                directory,
                "gnss_location.csv",
                "timestamp_ns,latitude_deg,longitude_deg,altitude_m,horizontal_accuracy_m,vertical_accuracy_m,speed_mps,bearing_deg"
            )

            rawWriter = createWriter(
                directory,
                "gnss_raw_measurements.csv",
                "event_elapsed_realtime_ns,gnss_clock_time_nanos,full_bias_nanos,bias_nanos,bias_uncertainty_nanos,drift_nanos_per_second,drift_uncertainty_nanos_per_second,hardware_clock_discontinuity_count,svid,constellation_type,time_offset_nanos,state,received_sv_time_nanos,received_sv_time_uncertainty_nanos,cn0_db_hz,pseudorange_rate_mps,pseudorange_rate_uncertainty_mps,adr_state,adr_m,adr_uncertainty_m,carrier_frequency_hz,carrier_cycles,carrier_phase,carrier_phase_uncertainty,multipath_indicator,snr_db"
            )

            statusWriter = createWriter(
                directory,
                "gnss_status.csv",
                "timestamp_elapsed_realtime_ns,event,gps_provider_enabled,satellites_visible,satellites_used,mean_cn0_db_hz"
            )

            isRecording = true

            val gpsEnabled = try {
                locationManager.isProviderEnabled(LocationManager.GPS_PROVIDER)
            } catch (_: Exception) { false }
            logStatus(if (gpsEnabled) "recording_started_gps_enabled" else "recording_started_gps_disabled")
            if (!gpsEnabled) {
                onStatus("GPS provider is disabled; enable Location/GPS")
            } else {
                locationManager.requestLocationUpdates(
                    LocationManager.GPS_PROVIDER,
                    1000L,
                    0f,
                    this,
                    Looper.getMainLooper()
                )
                onStatus("GPS provider requested; waiting for satellite fix")
            }

            gnssStatusCallbackRegistered = try {
                locationManager.registerGnssStatusCallback(gnssStatusCallback, mainHandler)
            } catch (e: Exception) {
                logStatus("gnss_status_registration_failed_${e.javaClass.simpleName}")
                false
            }
            if (!gnssStatusCallbackRegistered) logStatus("gnss_status_callback_unavailable")

            // Handler-based API: compatible with API 26+
            // and avoids the Android 11 Executor-overload issue.
            rawCallbackRegistered =
                locationManager.registerGnssMeasurementsCallback(
                    gnssCallback,
                    mainHandler
                )

            logStatus(if (rawCallbackRegistered) "raw_measurements_callback_registered" else "raw_measurements_callback_unavailable")
            if (rawCallbackRegistered) {
                onStatus("GNSS callbacks registered; waiting for satellite data")
            } else {
                onStatus("GNSS status/location requested; raw measurements unavailable on this device")
            }

            return true

        } catch (e: Exception) {

            stop()
            onStatus("GNSS error: ${e.message}")
            return false
        }
    }

    // ---------------- FILE CREATION ----------------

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

    // ---------------- STOP GNSS RECORDING ----------------

    fun stop() {

        if (!isRecording) return

        isRecording = false

        try {
            locationManager.removeUpdates(this)
        } catch (_: Exception) {
        }

        try {
            if (gnssStatusCallbackRegistered) {
                locationManager.unregisterGnssStatusCallback(gnssStatusCallback)
            }
        } catch (_: Exception) { }
        gnssStatusCallbackRegistered = false

        try {
            if (rawCallbackRegistered) {
                locationManager.unregisterGnssMeasurementsCallback(
                    gnssCallback
                )
            }
        } catch (_: Exception) {
        }

        rawCallbackRegistered = false

        // Queued writes execute before the writers are closed.
        executor.execute {

            listOf(locationWriter, rawWriter, statusWriter).forEach {
                try {
                    it?.flush()
                    it?.close()
                } catch (_: Exception) {
                }
            }

            locationWriter = null
            rawWriter = null
            statusWriter = null

            onStatus("GNSS recording stopped")
        }
    }
}
