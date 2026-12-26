package com.example.robotnavigation

import java.io.File
import android.Manifest
import android.app.AlertDialog
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.hardware.GeomagneticField
import android.annotation.SuppressLint
import android.os.Looper
import com.google.android.gms.location.*
import kotlin.math.*
import android.os.SystemClock
import android.widget.EditText
import android.text.InputType
import android.content.pm.PackageManager
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Build
import android.os.Bundle
import android.widget.Button
import android.widget.RadioGroup
import android.widget.TextView
import android.widget.Toast
import androidx.activity.ComponentActivity

class MainActivity : ComponentActivity(), SensorEventListener {

    // Camera components
    private lateinit var robotCamera: RobotCamera
    private val CAMERA_PERMISSION_CODE = 101

    // Sensor components
    private lateinit var sensorManager: SensorManager

    // Interface components
    private lateinit var tvSensorStatus: TextView
    private lateinit var tvLiveData: TextView
    private lateinit var tvRecordingStatus: TextView

    private lateinit var btnStart: Button
    private lateinit var btnStop: Button

    // CSV loggers
    private lateinit var sensorLogger: SensorLogger
    private lateinit var gnssLogger: GnssLogger

    private var fusedLocationLogger: FusedLocationLogger? = null

    // Live sensor values
    private var accelData = "Waiting..."
    private var gyroData = "Waiting..."
    private var magData = "Waiting..."

    // Navigation engine
    private val navigationEngine =
        EskfNavigationEngine(enableWheelNhc = true)

    private var navigationTestActive = false
    private var lastNavigationDisplayNs = 0L
    private var navigationGyroCount = 0L

    // Localization mode. 1 = the phone's own location, 2 = INS.
    // Both are recorded and sent in either mode; the mode selects which one
    // the laptop treats as the robot's position.
    private lateinit var modeGroup: RadioGroup
    private var gpsMode = false
    private val phoneGps = PhoneGps()

    // Mode 2 always runs the INS. Mode 1 runs it for comparison only when the
    // compass and gyroscope allow it.
    private var insRunning = false
    private var lastCompass = 0.0

    // JSON exporter
    private var exporter: NavigationJsonExporter? = null

    private val jsonHandler =
        android.os.Handler(Looper.getMainLooper())

    private val jsonTick = object : Runnable {

        override fun run() {

            if (!navigationTestActive) return

            val now = SystemClock.elapsedRealtimeNanos()

            val ins = if (insRunning) navigationEngine.exportSnapshot(now) else null

            if (gpsMode) {
                phoneGps.packet(now, compassHeading(), ins)?.let { exporter?.offer(it) }
            } else {
                ins?.let { exporter?.offer(phoneGps.addTo(it.toJson(), now)) }
            }

            jsonHandler.postDelayed(this, 50L)
        }
    }

    private fun stopJson() {

        jsonHandler.removeCallbacks(jsonTick)

        exporter?.stop()
        exporter = null
    }

    // Configure UDP destination
    private fun configureOutput() {

        val input = EditText(this).apply {

            hint = "Laptop IP:port (optional)"

            inputType = InputType.TYPE_CLASS_TEXT

            setText(
                getPreferences(MODE_PRIVATE)
                    .getString("udp_target", "")
            )
        }

        AlertDialog.Builder(this)
            .setTitle("JSON output destination")
            .setMessage(
                "Enter laptop IPv4:port, or leave blank for files only. Keep phone still."
            )
            .setView(input)
            .setNegativeButton("Cancel", null)
            .setPositiveButton("Start") { _, _ ->

                val target = input.text.toString().trim()

                val host = target.substringBefore(':')

                val port =
                    target.substringAfter(':', "9000")
                        .toIntOrNull()

                val valid = host.split('.').let { parts ->

                    parts.size == 4 &&
                            parts.all {
                                (it.toIntOrNull() ?: -1) in 0..255
                            }
                }

                val freshHeading = readyHeading()

                if (
                    (freshHeading == null && !gpsMode) ||
                    (
                            target.isNotEmpty() &&
                                    (!valid || port == null || port !in 1..65535)
                            )
                ) {

                    Toast.makeText(
                        this,
                        if (gpsMode) "Enter a valid IPv4:port"
                        else "Wait for READY and enter a valid IPv4:port",
                        Toast.LENGTH_LONG
                    ).show()

                } else {

                    getPreferences(MODE_PRIVATE)
                        .edit()
                        .putString("udp_target", target)
                        .apply()

                    startNavigationRecording(
                        freshHeading,
                        host,
                        port ?: 9000
                    )
                }

            }.show()
    }

    // Heading initialization
    private var acc: FloatArray? = null
    private var mag: FloatArray? = null

    private var magAccuracy =
        SensorManager.SENSOR_STATUS_UNRELIABLE

    private var accTime = 0L
    private var magTime = 0L
    private var gyroTime = 0L

    private var gyroNorm = Double.POSITIVE_INFINITY
    private var stillSince = 0L

    private var warmFix: Location? = null
    private var warmActive = false

    private val warmClient by lazy {
        LocationServices.getFusedLocationProviderClient(this)
    }

    private val warmCallback = object : LocationCallback() {

        override fun onLocationResult(result: LocationResult) {

            result.lastLocation?.let {
                warmFix = it
            }
        }
    }

    // Phones without Google Play services have no fused location. Use
    // Android's own GPS and network providers on those.
    private var platformActive = false

    private val platformListener = object : LocationListener {

        override fun onLocationChanged(location: Location) {

            warmFix = location

            val satellite = location.provider == LocationManager.GPS_PROVIDER

            if (satellite) {
                // GnssLogger already hands satellite fixes to the INS.
                if (navigationTestActive) offerPhoneGps(location, "GNSS")
            } else {
                acceptLocation(location, "Network")
            }
        }

        // Android 10 and older call these, so they must exist.
        override fun onProviderEnabled(provider: String) {}
        override fun onProviderDisabled(provider: String) {}

        @Deprecated("Deprecated by Android")
        override fun onStatusChanged(provider: String?, status: Int, extras: Bundle?) {}
    }

    @SuppressLint("MissingPermission")
    private fun startPlatformLocation() {

        if (platformActive || !checkLocationPermission()) return

        platformActive = true

        val manager = getSystemService(LOCATION_SERVICE) as LocationManager

        for (provider in listOf(LocationManager.GPS_PROVIDER, LocationManager.NETWORK_PROVIDER)) {
            try {
                manager.requestLocationUpdates(
                    provider, 500L, 0f, platformListener, Looper.getMainLooper()
                )
            } catch (_: Exception) {
                // This phone does not have the provider.
            }
        }
    }

    private fun stopPlatformLocation() {

        if (!platformActive) return

        platformActive = false

        (getSystemService(LOCATION_SERVICE) as LocationManager)
            .removeUpdates(platformListener)
    }

    private fun offerPhoneGps(location: Location, source: String) {

        phoneGps.offer(
            source,
            location.elapsedRealtimeNanos,
            location.latitude,
            location.longitude,
            if (location.hasAccuracy()) location.accuracy.toDouble() else -1.0,
            if (location.hasSpeed()) location.speed.toDouble() else 0.0
        )
    }

    // Direction for mode 1, as a phone compass shows it. Works for an upright
    // phone (rear camera forward) and for one lying flat (top edge forward).
    private fun compassHeading(): Double {

        val a = acc ?: return lastCompass
        val m = mag ?: return lastCompass

        val r = FloatArray(9)

        if (!SensorManager.getRotationMatrix(r, null, a, m)) return lastCompass

        var east = -r[2].toDouble()
        var north = -r[5].toDouble()

        if (hypot(east, north) < 0.7) {
            east = r[1].toDouble()
            north = r[4].toDouble()
        }

        val declination = warmFix?.let {
            GeomagneticField(
                it.latitude.toFloat(), it.longitude.toFloat(), 0f,
                System.currentTimeMillis()
            ).declination.toDouble()
        } ?: 0.0

        lastCompass = (Math.toDegrees(atan2(east, north)) + declination + 360.0) % 360.0

        return lastCompass
    }

    @SuppressLint("MissingPermission")
    private fun startWarmup() {

        if (
            warmActive ||
            !checkLocationPermission() ||
            navigationTestActive
        ) return

        warmActive = true

        warmClient.requestLocationUpdates(

            LocationRequest.Builder(
                Priority.PRIORITY_HIGH_ACCURACY,
                500L
            )
                .setMinUpdateIntervalMillis(200L)
                .setMaxUpdateDelayMillis(0L)
                .setWaitForAccurateLocation(false)
                .build(),

            warmCallback,
            Looper.getMainLooper()

        ).addOnFailureListener {

            warmActive = false

            startPlatformLocation()
        }
    }

    private fun stopWarmup() {

        warmActive = false

        warmClient.removeLocationUpdates(warmCallback)
    }

    private fun automaticHeading(): Double? {

        val a = acc ?: return null
        val m = mag ?: return null

        val now = SystemClock.elapsedRealtimeNanos()

        if (
            listOf(accTime, magTime, gyroTime)
                .any { now - it !in 0L..500_000_000L }
        ) return null

        val norm = sqrt(
            m.sumOf { it.toDouble() * it }
        )

        if (
            magAccuracy <
            SensorManager.SENSOR_STATUS_ACCURACY_MEDIUM ||
            norm !in 25.0..65.0
        ) return null

        val r = FloatArray(9)

        if (
            !SensorManager.getRotationMatrix(
                r,
                null,
                a,
                m
            )
        ) return null

        // Robot forward direction = negative phone Z axis

        val east = -r[2].toDouble()
        val north = -r[5].toDouble()

        if (hypot(east, north) < 0.7) return null

        val fix = warmFix ?: return null

        if (
            !fix.hasAccuracy() ||
            fix.accuracy > 50f ||
            now - fix.elapsedRealtimeNanos
            !in 0L..10_000_000_000L
        ) return null

        val declination = GeomagneticField(

            fix.latitude.toFloat(),
            fix.longitude.toFloat(),

            if (fix.hasAltitude()) {
                fix.altitude.toFloat()
            } else {
                0f
            },

            System.currentTimeMillis()

        ).declination

        return (
                Math.toDegrees(atan2(east, north)) +
                        declination +
                        360.0
                ) % 360.0
    }

    private fun readyHeading(): Double? {

        if (
            stillSince == 0L ||
            SystemClock.elapsedRealtimeNanos() -
            stillSince < 2_000_000_000L
        ) return null

        return automaticHeading()
    }

    private val LOCATION_PERMISSION_CODE = 100

    // Application initialization
    override fun onCreate(savedInstanceState: Bundle?) {

        super.onCreate(savedInstanceState)

        setContentView(R.layout.activity_main)

        // Camera interface
        val tvCameraStatus = findViewById<TextView>(
            R.id.tvCameraStatus
        )

        val btnStartCamera = findViewById<Button>(
            R.id.btnStartCamera
        )

        // Initialize camera module
        robotCamera = RobotCamera(this) { status ->

            tvCameraStatus.text = status
        }

        btnStartCamera.setOnClickListener {

            if (
                checkSelfPermission(Manifest.permission.CAMERA)
                == PackageManager.PERMISSION_GRANTED
            ) {

                robotCamera.start()

            } else {

                requestPermissions(

                    arrayOf(
                        Manifest.permission.CAMERA
                    ),

                    CAMERA_PERMISSION_CODE
                )
            }
        }

        // Navigation interface
        tvSensorStatus =
            findViewById(R.id.tvSensorStatus)

        tvLiveData =
            findViewById(R.id.tvLiveData)

        tvRecordingStatus =
            findViewById(R.id.tvRecordingStatus)

        btnStart =
            findViewById(R.id.btnStart)

        btnStop =
            findViewById(R.id.btnStop)

        modeGroup =
            findViewById(R.id.modeGroup)

        gpsMode = getPreferences(MODE_PRIVATE).getBoolean("gps_mode", false)

        modeGroup.check(if (gpsMode) R.id.modeGps else R.id.modeIns)

        modeGroup.setOnCheckedChangeListener { _, id ->

            gpsMode = id == R.id.modeGps

            getPreferences(MODE_PRIVATE)
                .edit()
                .putBoolean("gps_mode", gpsMode)
                .apply()
        }

        // Initialize sensor manager
        sensorManager =
            getSystemService(SENSOR_SERVICE)
                    as SensorManager

        // Initialize sensor logger
        sensorLogger = SensorLogger(this) { message ->

            runOnUiThread {
                tvRecordingStatus.text = message
            }
        }

        // Initialize GNSS logger
        gnssLogger = GnssLogger(

            this,

            onLocation = {
                acceptLocation(it, "GNSS")
            }

        ) { message ->

            runOnUiThread {
                tvRecordingStatus.text = message
            }
        }

        checkSensors()

        // Start navigation recording
        btnStart.setOnClickListener {

            if (!checkLocationPermission()) {

                requestLocationPermission()

                return@setOnClickListener
            }

            // Mode 1 needs only a position, so it also starts on phones
            // without a gyroscope or a reliable compass.
            if (!gpsMode && readyHeading() == null) {

                Toast.makeText(
                    this,
                    "Keep phone upright and still; wait for location and reliable compass",
                    Toast.LENGTH_LONG
                ).show()

                return@setOnClickListener
            }

            configureOutput()
        }

        // Stop navigation recording
        btnStop.setOnClickListener {

            navigationTestActive = false
            insRunning = false
            setModeEnabled(true)

            stopJson()

            fusedLocationLogger?.stop()
            fusedLocationLogger = null

            gnssLogger.stop()
            sensorLogger.stop()

            btnStart.isEnabled = true
            btnStop.isEnabled = false

            startWarmup()
        }

        requestLocationPermission()
    }

    // The mode cannot change in the middle of a recording
    private fun setModeEnabled(enabled: Boolean) {

        for (i in 0 until modeGroup.childCount) {
            modeGroup.getChildAt(i).isEnabled = enabled
        }
    }

    // Accept GNSS or fused location updates
    private fun acceptLocation(
        location: Location,
        source: String
    ) {

        if (!navigationTestActive) return

        offerPhoneGps(location, source)

        if (
            !insRunning ||
            !location.hasAccuracy()
        ) return

        // Pass valid fused-location measurements to the ESKF even when their
        // reported accuracy exceeds 8 m. The ESKF applies its own measurement
        // covariance and innovation gate; rejecting all later fixes above an
        // arbitrary threshold prevents ongoing absolute-position corrections.

        navigationEngine.onLocationFix(

            location.elapsedRealtimeNanos,
            SystemClock.elapsedRealtimeNanos(),

            source,

            location.latitude,
            location.longitude,

            location.accuracy.toDouble()
        )
    }

    // Start recording and transmission
    private fun startNavigationRecording(
        heading: Double?,
        host: String,
        port: Int
    ) {

        val started = sensorLogger.start()

        if (started) {

            stopWarmup()

            phoneGps.reset()

            insRunning = heading != null

            if (heading != null) navigationEngine.resetFilter(heading)

            setModeEnabled(false)

            navigationGyroCount = 0L
            lastNavigationDisplayNs = 0L

            navigationTestActive = true

            val directory = sensorLogger.sessionDirectory

            if (directory != null) {

                exporter = NavigationJsonExporter(
                    directory,
                    host,
                    port
                )

                jsonHandler.post(jsonTick)

                gnssLogger.start(directory)

                fusedLocationLogger = FusedLocationLogger(

                    this,

                    File(
                        directory,
                        "network_location.csv"
                    ),

                    onLocation = {
                        acceptLocation(it, "Fused")
                    }

                ) { message ->

                    runOnUiThread {
                        tvRecordingStatus.text = message
                    }
                }

                fusedLocationLogger?.start()
            }

            btnStart.isEnabled = false
            btnStop.isEnabled = true
        }
    }

    // Check sensor availability
    private fun checkSensors() {

        val accelerometer =
            sensorManager.getDefaultSensor(
                Sensor.TYPE_ACCELEROMETER
            )

        val gyroscope =
            sensorManager.getDefaultSensor(
                Sensor.TYPE_GYROSCOPE
            )

        val magnetometer =
            sensorManager.getDefaultSensor(
                Sensor.TYPE_MAGNETIC_FIELD
            )

        tvSensorStatus.text = """
            SENSOR AVAILABILITY

            Accelerometer: ${if (accelerometer != null) "Available" else "Unavailable"}
            Gyroscope: ${if (gyroscope != null) "Available" else "Unavailable"}
            Magnetometer: ${if (magnetometer != null) "Available" else "Unavailable"}
        """.trimIndent()
    }

    override fun onResume() {

        super.onResume()

        registerSensor(Sensor.TYPE_ACCELEROMETER)
        registerSensor(Sensor.TYPE_GYROSCOPE)
        registerSensor(Sensor.TYPE_MAGNETIC_FIELD)

        startWarmup()
    }

    private fun registerSensor(type: Int) {

        val sensor =
            sensorManager.getDefaultSensor(type)

        if (sensor != null) {

            sensorManager.registerListener(
                this,
                sensor,
                SensorManager.SENSOR_DELAY_GAME
            )
        }
    }

    // Receive sensor measurements
    override fun onSensorChanged(event: SensorEvent) {

        val values = event.values

        when (event.sensor.type) {

            Sensor.TYPE_ACCELEROMETER -> {

                acc = values.copyOf()
                accTime = event.timestamp
            }

            Sensor.TYPE_MAGNETIC_FIELD -> {

                mag = values.copyOf()
                magTime = event.timestamp
                magAccuracy = event.accuracy
            }

            Sensor.TYPE_GYROSCOPE -> {

                gyroTime = event.timestamp

                gyroNorm = sqrt(
                    values.sumOf {
                        it.toDouble() * it
                    }
                )
            }
        }

        val an = acc?.let {

            sqrt(
                it.sumOf { x ->
                    x.toDouble() * x
                }
            )

        } ?: 0.0

        if (
            gyroNorm < 0.05 &&
            abs(an - 9.78836) < 0.6
        ) {

            if (stillSince == 0L) {

                stillSince = event.timestamp
            }

        } else {

            stillSince = 0L
        }

        // ESKF processing
        if (navigationTestActive && insRunning) {

            when (event.sensor.type) {

                Sensor.TYPE_ACCELEROMETER ->

                    navigationEngine.onAccelerometerEvent(

                        event.timestamp,
                        values[0],
                        values[1],
                        values[2]
                    )

                Sensor.TYPE_GYROSCOPE -> {

                    navigationEngine.onGyroscopeEvent(

                        event.timestamp,
                        values[0],
                        values[1],
                        values[2]
                    )

                    navigationGyroCount++
                }
            }
        }

        val reading = String.format(

            java.util.Locale.US,

            "X: %.3f | Y: %.3f | Z: %.3f",

            values[0],
            values[1],
            values[2]
        )

        when (event.sensor.type) {

            Sensor.TYPE_ACCELEROMETER ->
                accelData = reading

            Sensor.TYPE_GYROSCOPE ->
                gyroData = reading

            Sensor.TYPE_MAGNETIC_FIELD ->
                magData = reading
        }

        if (
            event.timestamp -
            lastNavigationDisplayNs < 100_000_000L
        ) return

        lastNavigationDisplayNs = event.timestamp

        tvLiveData.text = """
            ACCELEROMETER (m/s²)
            $accelData

            GYROSCOPE (rad/s)
            $gyroData

            MAGNETOMETER (µT)
            $magData

            ${navigationDisplay()}
        """.trimIndent()
    }

    private fun navigationDisplay(): String {

        if (!navigationTestActive) {

            val h = readyHeading()

            return if (gpsMode) {

                "MODE 1: PHONE GPS\n" +
                    (if (warmFix == null) "WAIT: no position yet. Is Location switched on?"
                    else "READY") +
                    (if (h == null) "\nINS comparison off until phone is still with a reliable compass"
                    else "\nINS comparison ready")

            } else if (h == null) {

                "MODE 2: INS\nWAIT: still phone + reliable compass + fresh location"

            } else {

                String.format(
                    java.util.Locale.US,
                    "MODE 2: INS\nREADY | Initial true heading %.1f deg",
                    h
                )
            }
        }

        val gpsStatus = phoneGps.status(SystemClock.elapsedRealtimeNanos())

        if (gpsMode) {

            return "MODE 1: PHONE GPS\n" + gpsStatus +
                "\n" + (if (insRunning) "INS also recorded for comparison"
                    else "INS comparison off in this recording") +
                "\n" + (exporter?.status ?: "JSON inactive")
        }

        val nav =
            navigationEngine.getCurrentDashboardMessage()

        val position = if (navigationEngine.hasGnssOrigin) {

            String.format(

                java.util.Locale.US,

                "Lat: %.7f | Lon: %.7f",

                nav.latitude,
                nav.longitude
            )

        } else {

            "Position unavailable"
        }

        return String.format(

            java.util.Locale.US,

            "MODE 2: INS\nESKF: %d gyro events | Speed: %.3f m/s | Heading (auto init): %.2f deg\n%s\n%s",

            navigationGyroCount,
            nav.speed_mps,
            nav.heading_deg,
            position,

            navigationEngine.locationStatus(
                SystemClock.elapsedRealtimeNanos()
            ) +
                    "\n" +
                    navigationEngine.localPositionStatus() +
                    "\n" +
                    gpsStatus +
                    "\n" +
                    (exporter?.status ?: "JSON inactive")
        )
    }

    override fun onAccuracyChanged(
        sensor: Sensor?,
        accuracy: Int
    ) {
    }

    override fun onPause() {

        super.onPause()

        if (navigationTestActive) {

            btnStop.performClick()
        }

        stopWarmup()
        stopPlatformLocation()

        stillSince = 0L

        sensorManager.unregisterListener(this)
    }

    // Location permission check
    private fun checkLocationPermission(): Boolean {

        return checkSelfPermission(

            Manifest.permission.ACCESS_FINE_LOCATION

        ) == PackageManager.PERMISSION_GRANTED
    }

    private fun requestLocationPermission() {

        val missing = mutableListOf<String>()

        if (!checkLocationPermission()) {
            missing += Manifest.permission.ACCESS_FINE_LOCATION
            missing += Manifest.permission.ACCESS_COARSE_LOCATION
        }

        // Android 17 blocks sending to the laptop on the same Wi-Fi without it.
        val localNetwork = "android.permission.ACCESS_LOCAL_NETWORK"

        if (Build.VERSION.SDK_INT >= 37 &&
            checkSelfPermission(localNetwork) != PackageManager.PERMISSION_GRANTED
        ) missing += localNetwork

        if (missing.isNotEmpty()) {
            requestPermissions(missing.toTypedArray(), LOCATION_PERMISSION_CODE)
        }
    }

    // Handle both camera and location permissions
    override fun onRequestPermissionsResult(
        requestCode: Int,
        permissions: Array<String>,
        grantResults: IntArray
    ) {
        super.onRequestPermissionsResult(

            requestCode,
            permissions,
            grantResults
        )

        // Camera permission
        if (requestCode == CAMERA_PERMISSION_CODE) {

            if (
                checkSelfPermission(
                    Manifest.permission.CAMERA
                ) == PackageManager.PERMISSION_GRANTED
            ) {

                robotCamera.start()

            } else {

                Toast.makeText(

                    this,
                    "Camera permission denied",
                    Toast.LENGTH_SHORT

                ).show()
            }

            return
        }

        // Location permission
        if (requestCode == LOCATION_PERMISSION_CODE) {

            if (checkLocationPermission()) {

                startWarmup()

                Toast.makeText(

                    this,
                    "Location permission granted",
                    Toast.LENGTH_SHORT

                ).show()

            } else {

                Toast.makeText(

                    this,
                    "Precise location permission denied",
                    Toast.LENGTH_LONG

                ).show()
            }
        }
    }

    // Resource cleanup
    override fun onDestroy() {

        if (::robotCamera.isInitialized) {

            robotCamera.close()
        }

        super.onDestroy()

        stopJson()

        sensorManager.unregisterListener(this)

        fusedLocationLogger?.stop()
        fusedLocationLogger = null

        gnssLogger.stop()
        sensorLogger.stop()
    }
}
