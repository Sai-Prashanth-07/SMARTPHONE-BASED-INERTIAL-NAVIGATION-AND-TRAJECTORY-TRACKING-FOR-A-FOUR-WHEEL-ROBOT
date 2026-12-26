package com.example.robotnavigation

import java.util.Locale
import kotlin.math.*

data class DashboardNavMessage(
    val timestamp_ns: Long,
    val latitude: Double,
    val longitude: Double,
    val heading_deg: Double,
    val speed_mps: Double,
    val east_m: Double = 0.0,
    val north_m: Double = 0.0,
    val session: String = "",
    val motion: String = "unknown"
) {
    fun toJson(): String {
        return String.format(
            Locale.US,
            """{"timestamp_ns":%d,"latitude":%.7f,"longitude":%.7f,"heading_deg":%.2f,"speed_mps":%.4f,"engine":"R5","east_m":%.5f,"north_m":%.5f,"session":"%s","motion":"%s"}""",
            timestamp_ns, latitude, longitude, heading_deg, speed_mps, east_m, north_m, session, motion
        )
    }
}

class EskfNavigationEngine(
    private val enableWheelNhc: Boolean = true // Enable only when the phone is rigidly mounted to a wheeled robot
) {
    private val accBiasInit = doubleArrayOf(0.399062, -0.155679, 0.167752)
    private val accScale = doubleArrayOf(1.000380, 1.004061, 1.001456)
    private val gyroBiasInit = doubleArrayOf(-0.00001825, 0.00000012, -0.00000842)

    // Locked-in Phone-to-Robot Rotation Matrix (FRD: X=Forward, Y=Right, Z=Down)
    // Vertical, backside facing FRONT of robot, screen facing BACK, port DOWN
    private fun phoneToRobot(v: DoubleArray): DoubleArray {
        return doubleArrayOf(
            -v[2], // X_robot (Forward) = -Z_phone
            v[0], // Y_robot (Right)   = +X_phone
            -v[1]  // Z_robot (Down)    = -Y_phone
        )
    }

    private val asdAccRobot = doubleArrayOf(2.80e-3, 1.65e-3, 1.59e-3)
    private val asdGyroRobot = doubleArrayOf(1.19e-4, 1.17e-4, 1.53e-4)
    private val asdAccBias = doubleArrayOf(2.5e-4, 2.5e-4, 2.5e-4)
    private val asdGyroBias = doubleArrayOf(1.5e-5, 1.5e-5, 1.5e-5)

    private val gravityLocal = 9.78836
    private val wgs84A = 6378137.0
    private val wgs84E2 = 0.00669437999014

    private var p = DoubleArray(3)
    private var v = DoubleArray(3)
    private var q = doubleArrayOf(1.0, 0.0, 0.0, 0.0)
    private var ba = DoubleArray(3)
    private var bg = DoubleArray(3)

    private var P = Array(15) { DoubleArray(15) }
    private val qDiag = DoubleArray(12)

    @Volatile var hasGnssOrigin = false
        private set
    private var lat0Deg = 13.0237083
    private var lon0Deg = 80.2182067
    private var alt0M = 0.0

    private var sessionId = ""
    private var localE = 0.0
    private var localN = 0.0
    private var lastAccTimestampNs: Long = 0L
    private var lastAccRobot = DoubleArray(3)
    private var hasAccSample = false

    private var lastGyroTimestampNs: Long = 0L
    private var latestTimestampNs: Long = 0L
    private var lastPredictionNs = 0L

    private val windowSize = 50
    private val accRing = Array(windowSize) { DoubleArray(3) }
    private val gyroRing = Array(windowSize) { DoubleArray(3) }
    private var ringCount = 0
    private var ringIdx = 0

    private var stepCounter = 0L
    // The portrait mount maps rotation around the screen normal to body X.
    // Only consider a roll that began at rest, never an ordinary yaw turn.
    private var pivot = false
    private var preTurnQuiet = 0.0
    private var armedFor = 0.0
    private var yawTravel = 0.0
    private var pivotN = 0.0
    private var pivotE = 0.0
    private var yawIdle = 0.0
    private var pivotDuration = 0.0
    private var levelled = false
    private var departureN = 0.0
    private var departureE = 0.0

    private fun resetPivot() {
        pivot = false
        preTurnQuiet = 0.0
        armedFor = 0.0
        yawTravel = 0.0
        yawIdle = 0.0
        pivotDuration = 0.0
        levelled = false
        departureN = 0.0
        departureE = 0.0
    }

    private var rollHold = false
    private var rollEvidence = 0.0
    private var rollIdle = 0.0
    private var rollNorth = 0.0
    private var rollEast = 0.0
    private var translationTime = 0.0
    private var crossTurn = 0.0
    private var northImpulse = 0.0
    private var eastImpulse = 0.0
    private var restAge = Double.POSITIVE_INFINITY

    private fun clearRoll() {
        rollHold = false
        rollEvidence = 0.0
        rollIdle = 0.0
        translationTime = 0.0
        crossTurn = 0.0
        northImpulse = 0.0
        eastImpulse = 0.0
        restAge = Double.POSITIVE_INFINITY
    }

    // Raw stability is independent of the navigation state. In particular
    // a bad tilt or velocity cannot disable this timer.
    private var baseForce = DoubleArray(3)
    private var released = false
    private var steadyNorth = 0.0
    private var steadyEast = 0.0
    private var stillTime = 0.0
    private val recentForce = DoubleArray(3)
    private var restAnchor = DoubleArray(3)
    private var driftTime = 0.0

    private fun checkRawRest(dt: Double): Boolean {
        val n = ceil(0.32/dt).toInt().coerceIn(6,windowSize)
        if (ringCount < n) return false
        recentForce.fill(0.0)
        var spin2 = 0.0
        var meanSquare = 0.0
        for (j in 1..n) {
            val i = (ringIdx - j + windowSize) % windowSize
            for (k in 0..2) {
                val a = accRing[i][k]
                recentForce[k] += a/n
                meanSquare += a*a/n
                val w = gyroRing[i][k] - bg[k]
                spin2 += w*w/n
            }
        }
        val norm2 = recentForce.sumOf { it*it }
        val stable = spin2 < 0.052*0.052 && meanSquare - norm2 < 0.21*0.21 &&
                abs(sqrt(norm2)-gravityLocal) < 0.85
        if (!stable || stillTime == 0.0 ||
            (0..2).sumOf { (recentForce[it]-restAnchor[it]).pow(2) } > 0.085*0.085) {
            steadyNorth = v[0]
            steadyEast = v[1]
            restAnchor = recentForce.copyOf()
            stillTime = 0.0
            driftTime = 0.0
        }
        if (stable) stillTime = min(2.0,stillTime+dt)
        // Compare measured force to the last rest vector, never to the
        // integrated tilt. A coherent departure overrides the rest lock.
        val change = sqrt((0..2).sumOf { (recentForce[it]-baseForce[it]).pow(2) })
        if (!stable || change > 0.105) released = true
        if (!released && stable && change < 0.085) {
            driftTime = 0.0
            if (stillTime > 0.3) for (i in 0..2)
                baseForce[i] += (recentForce[i]-baseForce[i])*dt
            return true
        }
        if (stillTime < 0.20) return false
        val c = quatToRotmat(q)
        val north = (0..2).sumOf { c[0][it]*(recentForce[it]-ba[it]) }
        val east = (0..2).sumOf { c[1][it]*(recentForce[it]-ba[it]) }
        val leak = hypot(north,east)
        driftTime = if (leak > 0.05) driftTime + dt else max(0.0,driftTime-dt)
        // A short real start can look like a constant force. Allow that
        // impulse to finish. Stable gravity with sustained horizontal
        // acceleration instead indicates a bad level estimate.
        val lateral = abs(-c[1][0]*v[0] + c[0][0]*v[1])
        // Catch even a tiny sub-threshold bias when it accumulates over
        // time. A genuine constant-speed cruise has no such velocity change.
        val creeping = stillTime > 1.20 && hypot(v[0]-steadyNorth,v[1]-steadyEast) > 0.080
        val recover = creeping || driftTime > 0.95 ||
                (stillTime > 0.58 && lateral > 0.14 && lateral > 0.75*hypot(v[0],v[1])) ||
                (stillTime > 0.60 && abs(sqrt(norm2)-gravityLocal)>0.25)
        if (recover || (stopped && stillTime > 0.40 && change < 0.10)) {
            if (recover) driftTime = 1.0
            baseForce = recentForce.copyOf()
            released = false
        }
        return recover
    }

    private var rockingSeconds = 0.0
    private var disturbance = 0.0
    private var launchImpulse = 0.0
    private var cruiseEvidence = false
    private var peakSpeed = 0.0
    private var quietSeconds = 0.0
    private var stopped = false
    private var stopNorth = 0.0
    private var stopEast = 0.0
    private var motionSeconds = 0.0
    private var isInitialized = false
    private var initialHeadingRad = 0.0
    private var lastLocationNs = 0L
    private var lastSource = ""
    private var originAccuracy = 0.0
    private var lastAccuracy = Double.NaN
    private val initAccSamples = mutableListOf<DoubleArray>()
    // Learn the phone's gyro zero-rate offset from the initial stationary window.
    // This is deliberately independent of the later navigation state.
    private val initGyroSamples = mutableListOf<DoubleArray>()

    init {
        resetFilter()
    }

    @Synchronized
    fun resetFilter(initialHeadingDeg: Double = 0.0) {
        sessionId = java.util.UUID.randomUUID().toString()
        localE = 0.0
        localN = 0.0
        wheel = WheelState()
        stillTime = 0.0
        driftTime = 0.0
        rockingSeconds = 0.0
        disturbance = 0.0
        clearRoll()
        resetPivot()
        launchImpulse = 0.0
        cruiseEvidence = false
        initialHeadingRad = Math.toRadians(initialHeadingDeg)
        lastLocationNs = 0L
        lastSource = ""
        lastAccuracy = Double.NaN
        p = DoubleArray(3)
        v = DoubleArray(3)
        q = doubleArrayOf(1.0, 0.0, 0.0, 0.0)
        ba = DoubleArray(3)
        bg = DoubleArray(3)
        hasGnssOrigin = false
        latestTimestampNs = 0L
        lastPredictionNs = 0L

        P = Array(15) { DoubleArray(15) }
        val pInitDiag = doubleArrayOf(
            4.0, 4.0, 1.0,
            0.25, 0.25, 0.04,
            Math.toRadians(4.0).pow(2),
            Math.toRadians(4.0).pow(2),
            Math.toRadians(20.0).pow(2),
            0.0025, 0.0025, 0.0025,
            1.6e-5, 1.6e-5, 1.6e-5
        )
        for (i in 0 until 15) P[i][i] = pInitDiag[i]

        for (i in 0 until 3) {
            qDiag[i] = asdAccRobot[i].pow(2)
            qDiag[i + 3] = asdGyroRobot[i].pow(2)
            qDiag[i + 6] = asdAccBias[i].pow(2)
            qDiag[i + 9] = asdGyroBias[i].pow(2)
        }

        hasAccSample = false
        lastAccTimestampNs = 0L
        lastGyroTimestampNs = 0L
        ringCount = 0
        ringIdx = 0
        stepCounter = 0L
        peakSpeed = 0.0
        quietSeconds = 0.0
        motionSeconds = 0.0
        stopped = false
        stopNorth = 0.0
        stopEast = 0.0
        isInitialized = false
        initAccSamples.clear()
        initGyroSamples.clear()
    }

    @Synchronized
    fun onAccelerometerEvent(timestampNs: Long, axRaw: Float, ayRaw: Float, azRaw: Float) {
        if (timestampNs <= lastAccTimestampNs || !axRaw.isFinite() || !ayRaw.isFinite() || !azRaw.isFinite()) return
        val calPhone = doubleArrayOf(
            accScale[0] * (axRaw - accBiasInit[0]),
            accScale[1] * (ayRaw - accBiasInit[1]),
            accScale[2] * (azRaw - accBiasInit[2])
        )
        lastAccRobot = phoneToRobot(calPhone)
        if (enableWheelNhc && isInitialized)
            wheel.observeDrive(lastAccRobot[0], lastAccRobot[2], (timestampNs-lastAccTimestampNs)*1e-9)
        lastAccTimestampNs = timestampNs
        hasAccSample = true

        if (!isInitialized) {
            initAccSamples.add(lastAccRobot.copyOf())
            if (initAccSamples.size >= 40) {
                val meanAcc = DoubleArray(3)
                for (s in initAccSamples) {
                    meanAcc[0] += s[0]; meanAcc[1] += s[1]; meanAcc[2] += s[2]
                }
                val n = initAccSamples.size.toDouble()
                meanAcc[0] /= n; meanAcc[1] /= n; meanAcc[2] /= n

                val roll0 = atan2(-meanAcc[1], -meanAcc[2])
                val pitch0 = atan2(meanAcc[0], sqrt(meanAcc[1] * meanAcc[1] + meanAcc[2] * meanAcc[2]))
                q = eulerToQuat(roll0, pitch0, initialHeadingRad)
                // Estimate gyro bias only from low-rate samples collected before
                // initialization. A stationary bias error integrates directly
                // into heading error, which then rotates every acceleration.
                if (initGyroSamples.size >= 20) {
                    for (axis in 0..2) {
                        bg[axis] = initGyroSamples.sumOf { it[axis] } / initGyroSamples.size
                    }
                    for (axis in 0..2) {
                        P[12 + axis][12 + axis] = 2.5e-5
                    }
                }
                baseForce = meanAcc.copyOf()
                released = false
                isInitialized = true
            }
        }
    }

    @Synchronized
    fun onGyroscopeEvent(timestampNs: Long, gxRaw: Float, gyRaw: Float, gzRaw: Float) {
        if (timestampNs <= lastGyroTimestampNs || !gxRaw.isFinite() || !gyRaw.isFinite() || !gzRaw.isFinite()) return
        latestTimestampNs = timestampNs
        val calPhone = doubleArrayOf(
            gxRaw - gyroBiasInit[0],
            gyRaw - gyroBiasInit[1],
            gzRaw - gyroBiasInit[2]
        )
        val gyroRobot = phoneToRobot(calPhone)
        if (!hasAccSample || !isInitialized) {
            // Only collect samples consistent with a stationary phone. A
            // moving/turning phone must never contaminate the initial bias.
            if (!isInitialized && sqrt(gyroRobot.sumOf { it * it }) < 0.08 && initGyroSamples.size < 300) {
                initGyroSamples.add(gyroRobot.copyOf())
            }
            lastGyroTimestampNs = timestampNs
            return
        }

        if (lastGyroTimestampNs == 0L) {
            lastGyroTimestampNs = timestampNs
            return
        }

        val dt = (timestampNs - lastGyroTimestampNs) * 1e-9
        val accAgeS = abs(timestampNs - lastAccTimestampNs) * 1e-9
        lastGyroTimestampNs = timestampNs

        if (dt <= 0.0 || dt > 0.15 || accAgeS > 0.15) {
            resetSampleWindow()
            return
        }

        val accRobot = lastAccRobot.copyOf()
        accRing[ringIdx] = accRobot
        gyroRing[ringIdx] = gyroRobot
        ringIdx = (ringIdx + 1) % windowSize
        if (ringCount < windowSize) ringCount++

        if (enableWheelNhc) {
            wheelStep(accRobot, gyroRobot, dt)
            lastPredictionNs = timestampNs
            return
        }

        val rawStop = checkRawRest(dt)
        if (!pivot) updateRollEvidence(accRobot, gyroRobot, dt)
        val holdPosition = checkPivot(accRobot, gyroRobot, dt)
        // Dynamic tilt and vertical vibration make forward acceleration
        // ambiguous. Track their energy separately from smooth yaw/cruise.
        val force = hypot(accRobot[0], hypot(accRobot[1],accRobot[2]))
        val tiltRate = hypot(gyroRobot[0],gyroRobot[1])
        val excitation = min(1.0, abs(force-gravityLocal)/0.45) *
                min(1.0, tiltRate / 0.16)
        disturbance += (excitation-disturbance) * (1.0-exp(-dt/0.45))
        rockingSeconds = (rockingSeconds + if (disturbance > 0.19) dt else -2.0 * dt).coerceIn(0.0,5.0)
        predict(accRobot, gyroRobot, dt)
        lastPredictionNs = timestampNs
        stepCounter++

        // Test raw sensor stability independently of the filter state.
        // Neither runaway velocity nor an incorrect gravity projection should
        // permanently disable recovery. Quiet coasting is ambiguous without wheels.
        val quiet = checkStationary(accRobot, gyroRobot) ||
                stableVibration()
        quietSeconds = if (quiet) min(0.9, quietSeconds + dt) else 0.0
        // Detect starts along the robot's forward axis even while the long
        // variance window still contains mostly stationary samples.
        val bodyMatrix = quatToRotmat(q)
        val projection = hypot(bodyMatrix[0][0],bodyMatrix[1][0])
        val forward = if (projection < 0.35) 0.0 else
            (accRobot[0] - ba[0] + gravityLocal * bodyMatrix[2][0]) / projection
        val upright = abs(bodyMatrix[2][0]) < 0.10
        val startCandidate = if (upright) quiet && abs(forward) > 0.15 &&
                (cruiseEvidence || launchImpulse != 0.0 || abs(accRobot[0] - ba[0] - meanForce(0)) > 0.12) &&
                abs(accRobot[1]) < 0.4 && abs(accRobot[2] + gravityLocal) < 0.20 &&
                gyroRing.all { w -> w.all { abs(it) < 0.028 } } && abs(forward) < 1.0
        else abs(forward) > 0.12 && abs(forward) < 1.2 &&
                (cruiseEvidence || launchImpulse != 0.0 || abs(accRobot[0] - ba[0] - meanForce(0)) > 0.08) &&
                gyroRing.all { w -> w.all { abs(it) < 0.035 } }
        if (!quiet && stopped && !startCandidate && launchImpulse != 0.0 && projection > 0.35 && launchImpulse * forward > 0.0) {
            val body = quatToRotmat(q)
            for (i in 0..1) v[i] += body[i][0] * launchImpulse / projection
        }
        if (startCandidate && stopped) {
            if (launchImpulse * forward < 0.0) launchImpulse = 0.0
            launchImpulse += forward * dt
        } else launchImpulse = 0.0
        if (startCandidate && (cruiseEvidence || abs(launchImpulse) >= 0.012)) {
            if (stopped) {
                val body = quatToRotmat(q)
                for (i in 0..1) v[i] = body[i][0] * launchImpulse / projection
            }
            launchImpulse = 0.0
            cruiseEvidence = true
            quietSeconds = 0.0
            stopped = false
        }
        if (gyroRobot.any { abs(it) > 0.15 }) cruiseEvidence = false
        if (!quiet && !startCandidate) stopped = false
        if (!upright && !stopped && startCandidate && !cruiseEvidence && abs(forward) > 0.16) cruiseEvidence = true
        val speed = hypot(v[0], v[1])
        peakSpeed = max(peakSpeed, speed)
        if (rollHold) {
            // Propagate attitude through the roll, but do not integrate apparent
            // horizontal travel or train gyro bias on rotation samples.
            p[0] = rollNorth
            p[1] = rollEast
            v.fill(0.0)
            stopped = false
            motionSeconds = 0.0
            peakSpeed = 0.0
            if (quietSeconds >= 0.18) {
                recoverAtRest()
                stopped = true
                stopNorth = rollNorth
                stopEast = rollEast
                clearRoll()
            }
            return
        }
        if (holdPosition) {
            // Carry yaw through the turn. Never treat a turning gyro as bias.
            p[0] = pivotN
            p[1] = pivotE
            v.fill(0.0)
            motionSeconds = 0.0
            peakSpeed = 0.0
            stopped = false
            if (!levelled && yawIdle >= 0.45) {
                recoverAtRest()
                levelled = true
            }
            if (levelled && quietSeconds >= 0.20) {
                stopped = true
                stopNorth = p[0]
                stopEast = p[1]
                resetPivot()
            }
            return
        }
        // A level, smooth cruise can be as quiet as a stop. Require near-zero
        // velocity or evidence of braking, never just a timer during cruise.
        val residual = if (quiet) horizontalResidual() else 0.0
        val normalStop = quiet && quietSeconds >= 0.18 && ((speed < 0.078 && residual < 0.07) ||
                (!cruiseEvidence && speed < 0.20 && residual < 0.22))
        val recover = quiet && quietSeconds >= 0.30 &&
                ((peakSpeed - speed > max(0.04, peakSpeed * 0.50) && residual < 0.07) ||
                        (quietSeconds >= 0.65 && residual > 0.08 && !cruiseEvidence) ||
                        (residual > 0.36 && quietSeconds >= 0.75))
        val instantDelta = sqrt((0..2).sumOf { (accRobot[it]-baseForce[it]).pow(2) })
        val vibrationOnly = rawStop && abs(launchImpulse) < 0.012 &&
                instantDelta < 0.32 && !cruiseEvidence && abs(sqrt(recentForce.sumOf { it*it })-gravityLocal) > 0.25
        if (rawStop && (vibrationOnly || driftTime > 0.95 || instantDelta < 0.115 ||
                    (instantDelta < 0.30 && !startCandidate && abs(forward) < 0.15 && !cruiseEvidence))) {
            if (!stopped) {
                stopNorth = p[0]
                stopEast = p[1]
            }
            if (!stopped || driftTime > 0.95) recoverAtRest()
            stopped = true
            cruiseEvidence = false
            launchImpulse = 0.0
            motionSeconds = 0.0
        }
        if (!stopped && (normalStop || recover)) {
            stopped = true
            stopNorth = p[0]
            stopEast = p[1]
            motionSeconds = 0.0
            recoverAtRest()
        }
        if (stopped) { peakSpeed = 0.0; cruiseEvidence = false }
        if (!stopped) motionSeconds += dt
        // Level, straight coasting: use the averaged gravity direction to
        // bound slow pitch drift. Preserve velocity and ignore braking.
        if (!stopped && cruiseEvidence && motionSeconds > 1.6 &&
            ringCount == windowSize && stepCounter % 5L == 0L &&
            gyroRing.all { w -> w.all { abs(it) < 0.035 } } &&
            horizontalResidual() < 0.035) {
            val f = DoubleArray(3) { meanForce(it) }
            val R = quatToRotmat(q)
            val n = (0..2).sumOf { R[0][it]*f[it] }
            val e = (0..2).sumOf { R[1][it]*f[it] }
            val k = (1.0-exp(-dt*5/0.8))/gravityLocal
            q = normalizeQuat(quatMultiply(smallAngleQuat(doubleArrayOf(-e*k,n*k,0.0)),q))
        }
        // During a confirmed stop, estimate gyro offset directly from the
        // window. A forced zero velocity must not train attitude or bias.
        if (stepCounter % 10L == 0L) {
            if (stopped && launchImpulse == 0.0 && quietSeconds >= 0.45 && ringCount == windowSize) {
                // Apply actual ESKF measurement updates while the platform is
                // confidently stationary. These update functions previously
                // existed but were never called, leaving the filter without
                // ZUPT/ZARU corrections for velocity and gyro bias.
                val meanGyro = DoubleArray(3) { axis ->
                    gyroRing.sumOf { it[axis] } / ringCount
                }
                updateZupt(0.04)
                updateZaru(meanGyro, 0.003)
                if (horizontalResidual() < 0.07) recoverAtRest()
            }
        }
        // The map is planar. Vertical errors must not steer the horizontal track.
        p[2] = 0.0
        v[2] = 0.0
        if (stopped) {
            p[0] = stopNorth
            p[1] = stopEast
            v.fill(0.0)
        }
    }

    // Motion in the rolling plane. The phone can be pitched relative to the
    // chassis, so the horizontal forward vector is the projection of body X.
    // Use a signed speed along this axis, including when reversing.
    private class WheelState {
        var speed = 0.0
        var drive = 0.0
        var impulse = 0.0
        var spin = 0.0
        var roughness = 0.0
        var quiet = 0.0
        var opposingImpulse = 0.0
        var cruiseTime = 0.0
        var coherentSeconds = 0.0
        var previousDrive = 0.0
        var slowDrive = 0.0
        var settledMotor = 0.0
        var levelTime = 0.0
        var braking = false
        var locked = false
        var wasRough = false
        var peak = 0.0
        var restForce = DoubleArray(3)
        var steadySpeed = 0.0
        var cleanTurn = true
        var exitImpulse = 0.0
        var yawPivot = false
        var rollingSeconds = 0.0
        var turnIdle = 0.0

        // Integrate each actual accelerometer sample once. Gyro callbacks
        // may repeat or skip samples during motor vibration.
        private var base = Double.NaN
        private var mean = 0.0
        private var variance = 0.0
        private var stableAge = 0.0
        private var armed = false
        private var age = 0.0
        private var integral = 0.0
        private var filtered = 0.0
        private var launch = 0.0
        private var opposing = 0.0
        private var quietTime = 0.0
        private var vibrationTime = 0.0
        private var spinTime = 0.0
        private var candidateQuiet = 0.0
        var rolling = 0.0
        var brakeHold = false

        // Vertical vibration tells floor driving apart from a pivot or a stop.
        // Recorded on this robot: driving 0.31..0.90, pivots and stops mostly
        // below 0.24 m/s2. A turn or a wobble may precede a start, so this
        // path needs no quiet interval and no clean launch impulse.
        private var upMean = Double.NaN
        private var upVariance = 0.0
        private var shakeTime = 0.0
        private var smoothTime = 0.0
        private var direction = 1.0
        private var cruise = 0.22 // replaced by each launch measured below

        private fun endRoll() {
            rolling = 0.0
            armed = false
            brakeHold = true
            stableAge = 0.0
        }

        // Baseline, onset, impulse and vibration must share one timebase.
        // The gyroscope callback rate can differ from the accelerometer.
        fun observeDrive(force: Double, vertical: Double, dt: Double) {
            if (dt in 0.0001..0.06 && upMean.isFinite()) {
                val ku = 1.0-exp(-dt/0.15)
                val du = vertical-upMean
                upVariance = (1.0-ku)*(upVariance+ku*du*du)
                upMean += ku*du
            } else if (!upMean.isFinite()) upMean = vertical
            val shake = sqrt(upVariance)
            shakeTime = if (shake>0.30) shakeTime+dt else 0.0
            smoothTime = if (shake<0.25) smoothTime+dt else 0.0
            if (shake<0.10) direction = 1.0
            trackLaunch(force, dt)
            // A launch in progress is measured first. Otherwise sustained
            // driving vibration continues at the last measured cruise speed.
            if (rolling==0.0 && !(armed && age>0.0) && shakeTime>=0.15) {
                rolling = direction*cruise
                opposing = 0.0
                quietTime = 0.0
                armed = false
            } else if (rolling!=0.0 && smoothTime>0.10) endRoll()
        }

        private fun trackLaunch(force: Double, dt: Double) {
            // A short delivery gap during an established roll must not erase
            // velocity. Never integrate a single reading over the missing interval.
            if (rolling!=0.0 && dt>0.060 && dt<=0.100) return
            if (dt !in 0.0001..0.06 || !base.isFinite()) {
                if (rolling != 0.0) endRoll()
                base = force
                mean = force
                variance = 0.0
                armed = false
                stableAge = 0.0
                return
            }
            val k = 1.0-exp(-dt/0.09)
            val delta = force-mean
            variance = (1.0-k)*(variance+k*delta*delta)
            mean += k*delta
            val sigma = sqrt(variance)
            spinTime = if (abs(spin)>0.20) spinTime+dt else max(0.0,spinTime-2*dt)
            // An isolated tap must not occupy the whole launch window.
            // Return immediately to the same stable baseline after the tap.
            if (armed && age>0.0 && rolling==0.0) {
                candidateQuiet = if (sigma<0.115 && abs(force-base)<0.075 &&
                    abs(integral)<0.025) candidateQuiet+dt else 0.0
                if (candidateQuiet>=0.06) {
                    age = 0.0
                    integral = 0.0
                    launch = 0.0
                    filtered = 0.0
                    vibrationTime = 0.0
                    candidateQuiet = 0.0
                }
            }
            if (rolling == 0.0 && (!armed || age == 0.0)) {
                stableAge = if (sigma<0.060 && abs(spin)<0.06) stableAge+dt else 0.0
                if (stableAge>0.18 && abs(force-mean)<0.075 && abs(speed)<0.035) {
                    base = mean
                    brakeHold = false
                    armed = true
                    age = 0.0
                    vibrationTime = 0.0
                    integral = 0.0
                    filtered = 0.0
                    launch = 0.0
                    return
                }
            }
            if (!armed && rolling==0.0) return
            val a = force-base
            // Detect a powered start from the onset of vibration. The
            // independent low-noise path still handles a smooth start.
            if (armed && age==0.0 && sigma<0.14 && abs(a)<0.38) return
            filtered += (a-filtered)*(1-exp(-dt/0.08))
            if (rolling!=0.0) {
                quietTime = if (sigma<0.21) quietTime+dt else 0.0
                // Knocks and swerves are not a stop while the floor vibration
                // of driving continues.
                val driving = shakeTime>0.0
                opposing = if (driving) 0.0 else
                    max(0.0,opposing*exp(-dt/0.35)-sign(rolling)*filtered*dt)
                if (opposing>max(0.075,abs(rolling)*0.45) || quietTime>0.10 ||
                    (!driving && spinTime>0.14)) endRoll()
                return
            }
            age += dt
            integral += a*dt
            launch += (integral-launch)*(1-exp(-dt/0.08))
            if (sigma>0.32) vibrationTime += dt
            if (age>0.55 || spinTime>0.10) {
                direction = if (integral < -0.075) -1.0 else 1.0
                armed=false
                stableAge=0.0
                return
            }
            // A brief impact or alternating vibration alone is insufficient.
            if (age>=0.30 && vibrationTime>0.14 && sigma>0.32 &&
                abs(launch) in 0.10..0.55 && launch*integral>0.0 && abs(integral)>0.075) {
                rolling = launch.coerceIn(-0.30,0.30)
                direction = sign(rolling)
                if (rolling>0.0) cruise = rolling.coerceIn(0.18,0.26)
                opposing = 0.0
                armed = false
                quietTime = 0.0
            }
        }
    }
    private var wheel = WheelState()

    private fun wheelStep(acc: DoubleArray, gyro: DoubleArray, dt: Double) {
        val w = wheel
        val oldN = p[0]
        val oldE = p[1]
        val oldVN = v[0]
        val oldVE = v[1]
        val yaw0 = quatToEuler(q).third
        predict(acc, gyro, dt)
        val yaw = quatToEuler(q).third
        val turn = atan2(sin(yaw - yaw0), cos(yaw - yaw0))
        val mid = yaw0 + turn * 0.5
        val along = ((v[0]-oldVN)*cos(mid) + (v[1]-oldVE)*sin(mid)) / dt
        val k = 1.0 - exp(-dt / 0.10)
        w.spin += k * (turn/dt - w.spin)
        w.drive += k * (along - w.drive)

        // Use a time window, since Android can change the delivery rate.
        val count = min(ringCount, ceil(0.20/dt).toInt().coerceIn(4, windowSize))
        val f = DoubleArray(3)
        val b = DoubleArray(3)
        var energy = 0.0
        var forward2 = 0.0
        var rate2 = 0.0
        var normMean = 0.0
        for (j in 1..count) {
            val index = (ringIdx + windowSize - j) % windowSize
            var a2 = 0.0
            for (i in 0..2) {
                val a = accRing[index][i]
                val g = gyroRing[index][i]
                f[i] += a / count
                b[i] += g / count
                a2 += a*a
                rate2 += (g-bg[i]).pow(2) / count
            }
            forward2 += accRing[index][0].pow(2) / count
            energy += a2 / count
            normMean += sqrt(a2) / count
        }
        val vibration = sqrt(max(0.0, energy - f.sumOf { it*it }))
        val vertical2 = max(0.0, energy - normMean*normMean)
        val forwardStd = sqrt(max(0.0, forward2 - f[0]*f[0]))
        val sidewaysVibration = vibration < 0.25 && forwardStd < 0.055 && vertical2 < 0.045*0.045
        val stable = (vibration < 0.135 || sidewaysVibration) && rate2 < 0.019*0.019 &&
                abs(normMean-gravityLocal) < 0.65
        val changed = (0..2).sumOf { (w.restForce[it]-f[it]).pow(2) } > 0.065*0.065
        if (!stable || changed || w.quiet == 0.0) {
            w.restForce = f
            w.quiet = 0.0
            w.steadySpeed = w.speed
        }
        w.quiet = if (stable) w.quiet + dt else 0.0
        // Distinguish a clean change of longitudinal force from a shock.
        val noisy = ((vibration-0.20)/0.30).coerceIn(0.0,1.0) *
                (sqrt(rate2)/0.030).coerceIn(0.0,1.0) *
                ((sqrt(vertical2)-0.035)/0.085).coerceIn(0.0,1.0)
        w.roughness += (noisy - w.roughness) * (1.0-exp(-dt/0.18))
        // A clean, signed longitudinal pulse may last longer than the
        // stationarity window. Do not teach this pulse to the gravity model.
        val lowSpin = rate2 < 0.030*0.030 && abs(w.spin) < 0.045
        val clean = lowSpin && vibration < 0.20 && !w.locked && !w.wasRough
        w.slowDrive += (w.drive-w.slowDrive)*(1.0-exp(-dt/0.12))
        val consistent = clean && abs(w.drive) >= 0.017 && w.previousDrive*w.drive > 0
        w.coherentSeconds = if (consistent) w.coherentSeconds + dt else 0.0
        w.previousDrive = w.drive
        val gentle = consistent && w.coherentSeconds >= 0.10
        // A stationary motor can vibrate even after a brake. Require
        // small mean drive and low spin before accepting another start.
        if (w.braking && !w.locked && lowSpin && vibration < 0.32 && abs(w.drive)<0.040) {
            w.settledMotor += dt
            if (w.settledMotor >= 0.25) {
                w.braking = false
                w.wasRough = false
                w.rollingSeconds = 0.0
                w.peak = 0.0
                w.impulse = 0.0
            }
        } else w.settledMotor = 0.0
        // Tiny pitch errors integrate into speed drift. Reject residual
        // drive after sustained steady cruise, preserving signed speed.
        val cruising = !gentle && w.speed != 0.0 && !w.wasRough && abs(w.drive)<0.055 &&
                vibration < 0.20 && rate2 < 0.025*0.025
        if (cruising) {
            w.cruiseTime = min(1.0, w.cruiseTime + dt)
        } else {
            w.cruiseTime = 0.0
        }
        val oldSpeed = w.speed
        val turning = abs(w.spin) > 0.18
        val rotating = abs(gyro[0]-bg[0]) > 0.22 || abs(gyro[1]-bg[1]) > 0.22
        if (turning || rotating) {
            w.turnIdle = 0.0
            val fromRest = w.speed == 0.0 && (abs(turn / dt) > 0.1 || rotating)
            val slowed = abs(w.speed) < max(0.085, w.peak * 0.5)
            val sharpAfterBrake = abs(w.spin) > 0.80 && w.opposingImpulse > 0.05
            if (fromRest || (w.wasRough && (slowed || sharpAfterBrake))) {
                w.locked = true
                if (turning) w.yawPivot = true
                if (abs(turn/dt)>0.08 && (forwardStd>0.09 || abs(along)>0.12)) w.cleanTurn = false
            }
        } else w.turnIdle += dt
        if (w.locked && w.turnIdle > 0.24 && w.quiet > 0.10) {
            q = eulerToQuat(atan2(-f[1],-f[2]), atan2(f[0],hypot(f[1],f[2])), yaw)
            w.locked = false
            w.yawPivot = false
            w.cleanTurn = true
            w.drive = 0.0
            w.impulse = 0.0
        }
        if (w.locked && w.cleanTurn && abs(turn/dt) < 0.06 && abs(along)>0.15 &&
                w.roughness<0.08 && !rotating && !w.wasRough && !w.braking) {
            w.locked = false
            w.yawPivot = false
        }
        // A rolling launch can follow a noisy pivot without any quiet
        // interval. Require a new coherent impulse after yaw subsides.
        if (w.locked && w.yawPivot && w.turnIdle > 0.14 && !stable &&
                abs(w.spin) < 0.10 && vibration > 0.12) {
            w.exitImpulse = w.exitImpulse*exp(-dt/0.25) + along*dt
            if (abs(w.exitImpulse)>0.060) {
                w.locked = false
                w.yawPivot = false
                w.cleanTurn = true
                w.braking = false
                w.impulse = w.exitImpulse
                w.rollingSeconds = 0.0
                w.wasRough = false
            }
        } else w.exitImpulse = 0.0
        if (w.rolling!=0.0) {
            w.locked = false
            w.yawPivot = false
            w.speed = w.rolling
            w.peak = abs(w.speed)
            w.braking = false
            w.wasRough = true
            w.impulse = 0.0
        } else {
            // Without evidence of driving the robot stands still. Never add
            // up raw forward force here: a tilt of 1 degree looks like
            // 0.17 m/s2 and would grow into metres per second at rest.
            w.speed = 0.0
            w.impulse = 0.0
            w.drive = 0.0
        }
        // Reject persistent tilt leakage independently of estimated speed.
        val creeping = w.quiet > 1.0 && abs(w.speed - w.steadySpeed)>0.065 &&
                (w.coherentSeconds>3.40 || (abs(w.drive)>0.12 && w.coherentSeconds>1.65) ||
                (!clean && abs(w.slowDrive)>0.04))
        val finishedBrake = w.peak>0.035 && abs(w.speed)<0.45*w.peak &&
                abs(w.slowDrive)<0.019 && abs(w.drive)<0.025
        // A steady force for this long at zero speed is gravity on a phone that
        // now sits at a different angle. Accept that angle as the new level.
        val rested = w.rolling==0.0 && w.speed==0.0 && w.quiet > 0.6
        val settling = rested || finishedBrake || w.wasRough || w.locked || creeping ||
                (w.braking && (abs(w.drive) < 0.035 || w.quiet > 0.85))
        if (w.rolling==0.0 && w.quiet > 0.12 && ((!gentle && abs(w.drive) < 0.035) || settling)) {
            if (settling || (w.speed!=0.0 && w.quiet<0.6 && abs(w.speed)<0.65*w.peak)) {
                w.speed = 0.0
                w.drive = 0.0
                w.slowDrive = 0.0
                w.levelTime = 1.0
                w.steadySpeed = 0.0
                w.peak = 0.0
                w.braking = false
                w.wasRough = false
                w.rollingSeconds = 0.0
                w.impulse = 0.0
            }
        }
        stopped = w.speed == 0.0
        if (stopped) motionSeconds = 0.0
        val ds = 0.5 * (w.speed + oldSpeed) * dt
        // Local odometry never incorporates a GNSS correction or reset.
        localN += ds*cos(mid)
        localE += ds*sin(mid)
        p[0] = oldN + ds*cos(mid)
        p[1] = oldE + ds*sin(mid)
        p[2] = 0.0
        // Apply the planar no-slip constraint to the velocity covariance.
        // Use the horizontal tangent even on a tilted phone mount.
        val n = cos(yaw)
        val e = sin(yaw)
        for (i in 0..14) {
            val u = n*P[3][i] + e*P[4][i]
            P[3][i] = n*u
            P[4][i] = e*u
            P[5][i] = 0.0
        }
        for (i in 0..14) {
            val u = n*P[i][3] + e*P[i][4]
            P[i][3] = n*u
            P[i][4] = e*u
            P[i][5] = 0.0
        }

        // Zero-rate update and gravity reference only on a settled mount.
        w.levelTime += dt
        if (stopped && w.quiet > 0.08 && w.levelTime >= 0.10 &&
                (settling || !clean || (abs(along)<0.020 && abs(w.drive)<0.014)) &&
                (rested || (abs(w.drive)<0.035 && (abs(along)<0.09 || settling) && abs(w.impulse)<0.005))) {
            w.levelTime = 0.0
            // Keep the zero-rate observation local to gyro bias. Old
            // position / accelerometer cross-covariances must not move the
            // stationary platform or alter longitudinal acceleration.
            for (i in 3..8) {
                for (j in 0..14) {
                    if (i != j) { P[i][j] = 0.0; P[j][i] = 0.0 }
                }
                P[i][i] = when (i) {
                    in 3..5 -> 0.0016
                    8 -> max(P[i][i], 1e-5)
                    else -> 0.0001
                }
            }
            for (i in 12..14) {
                for (j in 0..11) { P[i][j] = 0.0; P[j][i] = 0.0 }
                P[i][i] = max(P[i][i], 2e-7)
            }
            updateZupt(0.025)
            updateZaru(b, 0.002)
            q = eulerToQuat(atan2(-f[1],-f[2]), atan2(f[0],hypot(f[1],f[2])), yaw)
        }
        v[0] = w.speed*n
        v[1] = w.speed*e
        v[2] = 0.0
    }

    private fun resetSampleWindow() {
        if (enableWheelNhc) {
            wheel = WheelState()
            v.fill(0.0)
        }
        stillTime = 0.0
        driftTime = 0.0
        launchImpulse = 0.0
        cruiseEvidence = false
        // Skip a missing interval without applying a stale acceleration or
        // inventing a stop. Resume from the next synchronized pair.
        lastPredictionNs = 0L
        stopped = false
        motionSeconds = 0.0
        quietSeconds = 0.0
        peakSpeed = 0.0
        ringCount = 0
        ringIdx = 0
        resetPivot()
        clearRoll()
    }

    // A pivot is a yaw-dominated turn preceded by low speed and low vibration.
    // Project the rate onto gravity, so screen roll alone cannot arm a pivot.
    private fun checkPivot(acc: DoubleArray, gyro: DoubleArray, dt: Double): Boolean {
        if (rollHold || !hasGnssOrigin) {
            resetPivot()
            return false
        }
        val c = quatToRotmat(q)
        var yawRate = 0.0
        var rate2 = 0.0
        var north = 0.0
        var east = 0.0
        for (i in 0..2) {
            val w = gyro[i] - bg[i]
            yawRate += c[2][i] * w
            rate2 += w*w
            north += c[0][i] * (acc[i] - ba[i])
            east += c[1][i] * (acc[i] - ba[i])
        }
        val turning = abs(yawRate) > 0.18 && yawRate*yawRate > 0.70*rate2
        if (!pivot) {
            val threshold = if (disturbance > 0.05 && !cruiseEvidence) 0.25 else 0.14
            val slow = hypot(v[0], v[1]) < threshold && rate2 < 0.14*0.14 &&
                    hypot(north,east) < 0.65
            preTurnQuiet = if (slow) min(0.6, preTurnQuiet + dt) else max(0.0,preTurnQuiet - 3*dt)
            if (slow && preTurnQuiet >= 0.30) {
                armedFor = 0.45
                pivotN = p[0]
                pivotE = p[1]
                yawTravel = 0.0
            }
            armedFor -= dt
            if (armedFor <= 0.0 || hypot(v[0], v[1]) > 0.35) {
                yawTravel = 0.0
                return false
            }
            if (turning) yawTravel += yawRate * dt
            if (abs(yawTravel) < 0.075) return false
            pivot = true
            clearRoll()
        }
        pivotDuration += dt
        if (!turning && yawIdle == 0.0) {
            departureN = 0.0
            departureE = 0.0
        }
        yawIdle = if (turning) 0.0 else yawIdle + dt
        // Allow a short settling interval for the hand and the gravity estimate.
        // Release on sustained translation, a different rotation or timeout.
        val decay = exp(-dt / 0.35)
        departureN = decay*departureN + north.coerceIn(-2.5,2.5)*dt
        departureE = decay*departureE + east.coerceIn(-2.5,2.5)*dt
        val threshold = if (levelled) 0.10 else if (turning) 0.38 else 0.15
        if (hypot(departureN,departureE) > threshold ||
            rate2-yawRate*yawRate > 1.0 || pivotDuration > 8.0) {
            // Restore the evidence of departure rather than discarding the start.
            if (hypot(departureN, departureE) > threshold) {
                v[0] = departureN
                v[1] = departureE
            }
            resetPivot()
            return false
        }
        return true
    }

    private fun updateRollEvidence(acc: DoubleArray, gyro: DoubleArray, dt: Double) {
        if (stopped) {
            restAge = 0.0
            rollNorth = p[0]
            rollEast = p[1]
        } else restAge += dt
        if (!rollHold && (restAge > 0.45 || hypot(v[0], v[1]) > 0.16)) {
            clearRoll()
            return
        }
        val rollRate = abs(gyro[0] - bg[0])
        val otherRate = hypot(gyro[1] - bg[1], gyro[2] - bg[2])
        val dominant = rollRate > 0.12 && rollRate > 2.0 * otherRate
        rollIdle = if (dominant) 0.0 else rollIdle + dt
        rollEvidence = if (dominant) rollEvidence + dt else max(0.0, rollEvidence - dt)
        crossTurn = max(0.0, crossTurn + dt * (otherRate - 0.4 * rollRate - 0.08))

        // Reject sustained horizontal acceleration. Clip short knocks for
        // classification only; a normal prediction still uses the sensor data.
        val c = quatToRotmat(q)
        var north = 0.0
        var east = 0.0
        for (i in 0..2) {
            north += c[0][i] * (acc[i] - ba[i])
            east += c[1][i] * (acc[i] - ba[i])
        }
        val decay = exp(-dt / 0.35)
        northImpulse = decay * northImpulse + dt * north.coerceIn(-2.0, 2.0)
        eastImpulse = decay * eastImpulse + dt * east.coerceIn(-2.0, 2.0)
        translationTime = if (hypot(northImpulse, eastImpulse) > 0.18) translationTime + dt else 0.0
        if (crossTurn > 0.10 || translationTime > 0.15 ||
            (rollHold && rollIdle > 1.6)) {
            clearRoll()
            return
        }
        if (rollEvidence >= 0.10 && !stopped) rollHold = true
    }

    // Use only one location stream at a time; fused and GNSS can be correlated.
    @Synchronized
    fun onLocationFix(timestampNs: Long, nowNs: Long, source: String,
                      latDeg: Double, lonDeg: Double, horizAccM: Double): Boolean {
        if (!isInitialized || latestTimestampNs == 0L) return false
        if (!latDeg.isFinite() || !lonDeg.isFinite() || latDeg !in -90.0..90.0 || lonDeg !in -180.0..180.0) return false
        if (!horizAccM.isFinite() || horizAccM <= 0.0 || horizAccM > 50.0) return false
        if (timestampNs <= 0L || nowNs - timestampNs !in 0L..3_000_000_000L) return false
        if (abs(latestTimestampNs - timestampNs) > 1_000_000_000L) return false
        if (lastLocationNs > 0L) {
            val elapsed = timestampNs - lastLocationNs
            if (elapsed < 1_000_000_000L) return false
            if (source != lastSource && elapsed < 4_000_000_000L && horizAccM >= lastAccuracy * 0.8) return false
        }
        val sigma = max(3.0, 2.0 * horizAccM)
        val variance = sigma * sigma
        if (!hasGnssOrigin) {
            originAccuracy = horizAccM
            lat0Deg = latDeg; lon0Deg = lonDeg; alt0M = 0.0
            p[0] = 0.0; p[1] = 0.0
            stopNorth = 0.0; stopEast = 0.0
            rollNorth = 0.0; rollEast = 0.0
            for (i in 0..1) {
                for (j in 0 until 15) { P[i][j] = 0.0; P[j][i] = 0.0 }
                P[i][i] = variance
            }
            hasGnssOrigin = true
        } else {
            val target = llhToNed(latDeg, lonDeg, alt0M)
            // Compare at the fix time, using a short constant-velocity approximation.
            val lag = (lastPredictionNs - timestampNs) * 1e-9
            target[0] += v[0] * lag
            target[1] += v[1] * lag
            val dn = target[0] - p[0]; val de = target[1] - p[1]
            val sn = P[0][0] + variance; val se = P[1][1] + variance
            val cross = P[0][1]; val det = sn * se - cross * cross
            if (det <= 0.0 || !det.isFinite()) return false
            val nis = (se * dn * dn - 2.0 * cross * dn * de + sn * de * de) / det
            if (!nis.isFinite() || nis > 16.0) return false
            // A plausible fix still confirms reception at rest, but must not
            // drag the stationary track around or create velocity through P.
            if (!stopped && !rollHold && !pivot && motionSeconds >= 0.3) {
                // Limit a single fix's influence using the horizontal covariance
                // trace as an upper bound on its largest eigenvalue. Inflate R
                // before updating so that P reflects the reduced information.
                val trace = max(0.0, P[0][0] + P[1][1])
                val interval = ((timestampNs - lastLocationNs) * 1e-9).coerceIn(0.0, 2.0)
                val budget = interval * (0.65 / max(1.0, horizAccM))
                val distance = hypot(dn, de)
                val effectiveR = max(variance, trace * (distance / budget - 1.0))
                // A position-only correction cannot change attitude or velocity.
                // Ignore sub-accuracy jitter while keeping fix age current.
                // The initial location uncertainty is common to the local
                // track. Do not inject it as fresh displacement on every fix.
                val radius = if (enableWheelNhc) hypot(originAccuracy, horizAccM) else horizAccM
                if (distance > radius) {
                    val localVariance = if (enableWheelNhc)
                        min(trace, 2.0 * (0.25 * hypot(p[0], p[1])).pow(2)) else trace
                    val gain = min(0.25, localVariance / (localVariance + 2.0 * effectiveR))
                    p[0] += gain * dn
                    p[1] += gain * de
                }
            }
        }
        lastLocationNs = timestampNs; lastSource = source; lastAccuracy = horizAccM
        return true
    }

    @Synchronized
    fun localPositionStatus(): String = if (!hasGnssOrigin) "Local origin pending" else
        String.format(Locale.US, "Local E: %.2f m | N: %.2f m | INS R6.1", p[1], p[0])

    @Synchronized
    fun locationStatus(nowNs: Long): String {
        if (!isInitialized) return "Initializing IMU — keep still"
        if (!hasGnssOrigin) return "Waiting for fresh location fix"
        val age = max(0.0, (nowNs - lastLocationNs) * 1e-9)
        val mode = if (age > 5.0) "Dead reckoning" else lastSource
        return String.format(Locale.US, "%s | Last fix: %.1f m | %.1f s ago", mode, lastAccuracy, age)
    }

    // Suppress uninitialized or stale IMU output.
    @Synchronized
    fun exportSnapshot(nowNs: Long): DashboardNavMessage? {
        if (!isInitialized || !hasGnssOrigin || lastPredictionNs <= 0L || lastLocationNs <= 0L) return null
        if (nowNs - lastPredictionNs !in 0L..250_000_000L) return null
        val m = getCurrentDashboardMessage()
        if (!m.latitude.isFinite() || m.latitude !in -90.0..90.0 || !m.longitude.isFinite() || m.longitude !in -180.0..180.0 || !m.heading_deg.isFinite() || !m.speed_mps.isFinite()) return null
        // Round heading without allowing 359.999 to serialize as 360.00.
        val heading = (round(m.heading_deg * 100.0) / 100.0) % 360.0
        return m.copy(timestamp_ns = lastPredictionNs, heading_deg = heading)
    }

    @Synchronized
    fun getCurrentDashboardMessage(): DashboardNavMessage {
        val (latDeg, lonDeg) = nedToLl(p[0], p[1])
        val (_, _, yawRad) = quatToEuler(q)
        var headingDeg = Math.toDegrees(yawRad) % 360.0
        if (headingDeg < 0.0) headingDeg += 360.0
        val speedMps = hypot(v[0], v[1])
        val tsOut = if (latestTimestampNs > 0L) latestTimestampNs else System.nanoTime()

        return DashboardNavMessage(
            timestamp_ns = tsOut,
            latitude = latDeg,
            longitude = lonDeg,
            heading_deg = headingDeg,
            speed_mps = speedMps,
            east_m = if (enableWheelNhc) localE else p[1],
            north_m = if (enableWheelNhc) localN else p[0],
            session = sessionId,
            motion = when {
                !enableWheelNhc -> "inertial"
                wheel.rolling!=0.0 -> "rolling"
                wheel.locked -> "pivot"
                wheel.brakeHold -> "brake"
                speedMps>0.0 -> "inertial"
                else -> "still"
            }
        )
    }

    private fun predict(accM: DoubleArray, gyroM: DoubleArray, dt: Double) {
        val fb = doubleArrayOf(accM[0] - ba[0], accM[1] - ba[1], accM[2] - ba[2])
        val wb = doubleArrayOf(gyroM[0] - bg[0], gyroM[1] - bg[1], gyroM[2] - bg[2])

        // Midpoint attitude reduces gravity leakage during handset rotation.
        val halfStep = smallAngleQuat(DoubleArray(3) { wb[it] * dt * 0.5 })
        val cBn = quatToRotmat(quatMultiply(q, halfStep))
        val aN = doubleArrayOf(
            cBn[0][0] * fb[0] + cBn[0][1] * fb[1] + cBn[0][2] * fb[2],
            cBn[1][0] * fb[0] + cBn[1][1] * fb[1] + cBn[1][2] * fb[2],
            cBn[2][0] * fb[0] + cBn[2][1] * fb[1] + cBn[2][2] * fb[2] + gravityLocal
        )

        // During a sustained tilt, gravity must move in the phone frame.
        // Only correct a contradictory gyro when the affected force component
        // stays flat for the whole short window. Exclude yaw and normal braking.
        val count = ceil(0.09 / dt).toInt().coerceIn(5, windowSize)
        val rate = hypot(wb[0], wb[1])
        if (!enableWheelNhc && !pivot && !rollHold && ringCount >= count && rate > 0.12 &&
            abs(wb[2]) < rate * 0.35 && abs(fb[2]) > gravityLocal * 0.94 &&
            abs(hypot(hypot(fb[0], fb[1]), fb[2]) - gravityLocal) < 0.10) {
            val axis = if (abs(wb[1]) > abs(wb[0])) 0 else 1
            val turnAxis = 1 - axis
            var consistent = true
            for (j in 1 until count) {
                val k = (ringIdx - 1 - j + windowSize) % windowSize
                if (abs(accRing[k][axis] - accM[axis]) > 0.10 ||
                    abs(gyroRing[k][turnAxis] - gyroM[turnAxis]) > 0.055) {
                    consistent = false
                    break
                }
            }
            if (consistent) {
                val gain = (1.0 - exp(-dt / 0.07)) / gravityLocal
                q = normalizeQuat(quatMultiply(smallAngleQuat(
                    doubleArrayOf(-gain*aN[1], gain*aN[0], 0.0)), q))
            }
        }
        // Complementary gravity correction in navigation coordinates.
        // No yaw correction. Reduce memory of integrated noise only while
        // the device is being rocked, retaining steady level travel.
        val weight = ((disturbance - 0.06)/0.18).coerceIn(0.0,1.0)
        if (weight > 0.0 && !pivot && !rollHold) {
            val sustained = (rockingSeconds - 1.0).coerceIn(0.0,1.0) * ((abs(cBn[2][0])-0.10)/0.15).coerceIn(0.0,1.0)
            val k = (1-exp(-weight*dt/(0.55 + 1.45*sustained))) / gravityLocal
            val scale = min(1.0, 1.6 / max(1e-6,hypot(aN[0],aN[1])))
            q = normalizeQuat(quatMultiply(smallAngleQuat(
                doubleArrayOf(-k*scale*aN[1], k*scale*aN[0],0.0)), q))
            val retain = exp(-weight*dt/(1.2+0.8*sustained))
            v[0] *= retain
            v[1] *= retain
        }
        for (i in 0 until 3) {
            p[i] += v[i] * dt + 0.5 * aN[i] * dt * dt
            v[i] += aN[i] * dt
        }
        q = normalizeQuat(quatMultiply(q, smallAngleQuat(doubleArrayOf(wb[0] * dt, wb[1] * dt, wb[2] * dt))))

        val phi = Array(15) { i -> DoubleArray(15) { j -> if (i == j) 1.0 else 0.0 } }
        phi[0][3] = dt; phi[1][4] = dt; phi[2][5] = dt

        val skF = skew(fb)
        for (r in 0 until 3) {
            for (c in 0 until 3) {
                var sum = 0.0
                for (k in 0 until 3) sum += cBn[r][k] * skF[k][c]
                phi[3 + r][6 + c] = -sum * dt
                phi[3 + r][9 + c] = -cBn[r][c] * dt
            }
        }

        val skW = skew(wb)
        for (r in 0 until 3) {
            for (c in 0 until 3) {
                phi[6 + r][6 + c] -= skW[r][c] * dt
            }
            phi[6 + r][12 + r] = -dt
        }

        val tmp = Array(15) { DoubleArray(15) }
        for (i in 0 until 15) {
            for (k in 0 until 15) {
                val aik = phi[i][k]
                if (aik == 0.0) continue
                for (j in 0 until 15) tmp[i][j] += aik * P[k][j]
            }
        }
        val pNext = Array(15) { DoubleArray(15) }
        for (i in 0 until 15) {
            for (j in 0 until 15) {
                var s = 0.0
                for (k in 0 until 15) s += tmp[i][k] * phi[j][k]
                pNext[i][j] = s
            }
        }

        for (r in 0 until 3) {
            for (c in 0 until 3) {
                var sAcc = 0.0
                for (k in 0 until 3) sAcc += cBn[r][k] * qDiag[k] * cBn[c][k]
                pNext[3 + r][3 + c] += sAcc * dt
            }
            pNext[6 + r][6 + r] += qDiag[3 + r] * dt
            pNext[9 + r][9 + r] += qDiag[6 + r] * dt
            pNext[12 + r][12 + r] += qDiag[9 + r] * dt
        }

        for (i in 0 until 15) {
            for (j in i until 15) {
                val avg = 0.5 * (pNext[i][j] + pNext[j][i])
                P[i][j] = avg
                P[j][i] = avg
            }
        }
    }

    private fun updateZupt(sigma: Double) {
        val H = Array(3) { DoubleArray(15) }
        H[0][3] = 1.0; H[1][4] = 1.0; H[2][5] = 1.0
        val rDiag = doubleArrayOf(sigma * sigma, sigma * sigma, sigma * sigma)
        val res = doubleArrayOf(-v[0], -v[1], -v[2])
        applyDiagMeasurement(H, res, rDiag, null)
    }

    private fun updateZaru(gyroM: DoubleArray, sigma: Double) {
        val H = Array(3) { DoubleArray(15) }
        H[0][12] = 1.0; H[1][13] = 1.0; H[2][14] = 1.0
        val rDiag = doubleArrayOf(sigma * sigma, sigma * sigma, sigma * sigma)
        val res = doubleArrayOf(gyroM[0] - bg[0], gyroM[1] - bg[1], gyroM[2] - bg[2])
        applyDiagMeasurement(H, res, rDiag, 11.34)
    }

    private fun updateHeightConstraint(downRef: Double, sigma: Double) {
        val H = Array(1) { DoubleArray(15) }
        H[0][2] = 1.0
        applyDiagMeasurement(H, doubleArrayOf(downRef - p[2]), doubleArrayOf(sigma * sigma), null)
    }

    private fun applyDiagMeasurement(
        H: Array<DoubleArray>,
        res: DoubleArray,
        rDiag: DoubleArray,
        chi2Thresh: Double?
    ): Boolean {
        val m = H.size
        if (chi2Thresh != null) {
            var nis = 0.0
            for (row in 0 until m) {
                var sRow = rDiag[row]
                for (i in 0 until 15) {
                    val hri = H[row][i]
                    if (hri == 0.0) continue
                    for (j in 0 until 15) {
                        sRow += hri * P[i][j] * H[row][j]
                    }
                }
                nis += (res[row] * res[row]) / sRow
            }
            if (nis > chi2Thresh) return false
        }

        for (row in 0 until m) {
            val h = H[row]
            val phT = DoubleArray(15)
            for (i in 0 until 15) {
                var s = 0.0
                for (j in 0 until 15) s += P[i][j] * h[j]
                phT[i] = s
            }
            var sInvDenom = rDiag[row]
            for (i in 0 until 15) sInvDenom += h[i] * phT[i]
            if (sInvDenom <= 1e-12) continue

            val err = res[row]
            val kVec = DoubleArray(15) { i -> phT[i] / sInvDenom }
            val dx = DoubleArray(15) { i -> kVec[i] * err }

            // Later scalar innovations are relative to the updated state.
            for (next in row + 1 until m) {
                for (i in 0 until 15) res[next] -= H[next][i] * dx[i]
            }
            p[0] += dx[0]; p[1] += dx[1]; p[2] += dx[2]
            v[0] += dx[3]; v[1] += dx[4]; v[2] += dx[5]
            q = normalizeQuat(quatMultiply(q, smallAngleQuat(doubleArrayOf(dx[6], dx[7], dx[8]))))
            for (i in 0 until 3) {
                ba[i] = (ba[i] + dx[9 + i]).coerceIn(-0.35, 0.35)
                bg[i] = (bg[i] + dx[12 + i]).coerceIn(-0.02, 0.02)
            }

            val pNew = Array(15) { DoubleArray(15) }
            for (i in 0 until 15) {
                for (j in i until 15) {
                    val pij = P[i][j] - kVec[i] * phT[j] - phT[i] * kVec[j] + kVec[i] * kVec[j] * sInvDenom
                    pNew[i][j] = pij
                    pNew[j][i] = pij
                }
            }
            P = pNew
        }
        return true
    }

    private fun checkStationary(accRobot: DoubleArray, gyroRobot: DoubleArray): Boolean {
        if (ringCount < 15) return false
        val gNorm = sqrt(gyroRobot[0]*gyroRobot[0] + gyroRobot[1]*gyroRobot[1] + gyroRobot[2]*gyroRobot[2])
        val aNorm = sqrt(accRobot[0]*accRobot[0] + accRobot[1]*accRobot[1] + accRobot[2]*accRobot[2])
        if (gNorm > 0.05 || abs(aNorm - gravityLocal) > 0.25) return false

        var maxAccStd = 0.0
        var maxGyroStd = 0.0
        for (axis in 0 until 3) {
            var sumA = 0.0; var sumG = 0.0
            for (k in 0 until ringCount) {
                sumA += accRing[k][axis]
                sumG += gyroRing[k][axis]
            }
            val meanA = sumA / ringCount
            val meanG = sumG / ringCount
            var varA = 0.0; var varG = 0.0
            for (k in 0 until ringCount) {
                val da = accRing[k][axis] - meanA
                val dg = gyroRing[k][axis] - meanG
                varA += da * da
                varG += dg * dg
            }
            maxAccStd = max(maxAccStd, sqrt(varA / ringCount))
            maxGyroStd = max(maxGyroStd, sqrt(varG / ringCount))
        }
        return maxGyroStd < 0.025 && (maxAccStd < 0.08 ||
                (maxAccStd < 0.115 && maxGyroStd < 0.008 && horizontalResidual() < 0.055))
    }

    // Test raw stability independently of estimated tilt. Accept a stable
    // gravity vector across two halves of a vibrating but rotation-free window.
    private fun stableVibration(): Boolean {
        if (ringCount != windowSize) return false
        val half = windowSize / 2
        var norm2 = 0.0
        for (axis in 0..2) {
            var first = 0.0
            var second = 0.0
            for (i in 0 until windowSize) {
                val k = (ringIdx + i) % windowSize
                if (abs(gyroRing[k][axis] - bg[axis]) > 0.02) return false
                val a = accRing[k][axis] - ba[axis]
                if (i < half) first += a else second += a
            }
            if (abs(first - second) / half > 0.045) return false
            val mean = (first + second) / windowSize
            if (accRing.any { abs(it[axis] - ba[axis] - mean) > 0.32 }) return false
            norm2 += mean * mean
        }
        return abs(sqrt(norm2) - gravityLocal) < 0.12
    }

    private fun meanForce(axis: Int): Double {
        var total = 0.0
        for (k in 0 until ringCount) total += accRing[k][axis]
        return total / ringCount - ba[axis]
    }

    private fun horizontalResidual(): Double {
        val c = quatToRotmat(q)
        var north = 0.0
        var east = 0.0
        for (i in 0..2) {
            val f = meanForce(i)
            north += c[0][i] * f
            east += c[1][i] * f
        }
        return hypot(north, east)
    }

    // Avoid injecting a large velocity residual through the attitude and bias
    // cross-covariances. Re-level using the quiet window, keeping yaw and origin.
    private fun recoverAtRest() {
        val f = DoubleArray(3) { meanForce(it) }
        val yaw = quatToEuler(q).third
        q = eulerToQuat(atan2(-f[1], -f[2]), atan2(f[0], hypot(f[1], f[2])), yaw)
        v.fill(0.0)
        for (i in 3..7) {
            for (j in 0..14) {
                P[i][j] = 0.0
                P[j][i] = 0.0
            }
            P[i][i] = if (i <= 5) 0.02 * 0.02 else Math.toRadians(2.0).pow(2)
        }
    }

    private fun llhToNed(latDeg: Double, lonDeg: Double, altM: Double): DoubleArray {
        val lat0 = Math.toRadians(lat0Deg)
        val sinLat = sin(lat0)
        val rM = wgs84A * (1.0 - wgs84E2) / (1.0 - wgs84E2 * sinLat * sinLat).pow(1.5)
        val rN = wgs84A / sqrt(1.0 - wgs84E2 * sinLat * sinLat)
        val north = Math.toRadians(latDeg - lat0Deg) * (rM + alt0M)
        val east = Math.toRadians(lonDeg - lon0Deg) * (rN + alt0M) * cos(lat0)
        val down = -(altM - alt0M)
        return doubleArrayOf(north, east, down)
    }

    private fun nedToLl(northM: Double, eastM: Double): Pair<Double, Double> {
        val lat0 = Math.toRadians(lat0Deg)
        val sinLat = sin(lat0)
        val rM = wgs84A * (1.0 - wgs84E2) / (1.0 - wgs84E2 * sinLat * sinLat).pow(1.5)
        val rN = wgs84A / sqrt(1.0 - wgs84E2 * sinLat * sinLat)
        val lat = lat0Deg + Math.toDegrees(northM / (rM + alt0M))
        val lon = lon0Deg + Math.toDegrees(eastM / ((rN + alt0M) * cos(lat0)))
        return Pair(lat, lon)
    }

    private fun skew(v: DoubleArray): Array<DoubleArray> = arrayOf(
        doubleArrayOf(0.0, -v[2], v[1]),
        doubleArrayOf(v[2], 0.0, -v[0]),
        doubleArrayOf(-v[1], v[0], 0.0)
    )

    private fun eulerToQuat(roll: Double, pitch: Double, yaw: Double): DoubleArray {
        val cr = cos(roll * 0.5); val sr = sin(roll * 0.5)
        val cp = cos(pitch * 0.5); val sp = sin(pitch * 0.5)
        val cy = cos(yaw * 0.5); val sy = sin(yaw * 0.5)
        return normalizeQuat(doubleArrayOf(
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy
        ))
    }

    private fun quatToRotmat(q: DoubleArray): Array<DoubleArray> {
        val w = q[0]; val x = q[1]; val y = q[2]; val z = q[3]
        return arrayOf(
            doubleArrayOf(1 - 2*(y*y + z*z), 2*(x*y - w*z),     2*(x*z + w*y)),
            doubleArrayOf(2*(x*y + w*z),     1 - 2*(x*x + z*z), 2*(y*z - w*x)),
            doubleArrayOf(2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x*x + y*y))
        )
    }

    private fun quatToEuler(q: DoubleArray): Triple<Double, Double, Double> {
        val w = q[0]; val x = q[1]; val y = q[2]; val z = q[3]
        val roll = atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
        val pitch = asin((2.0 * (w * y - z * x)).coerceIn(-1.0, 1.0))
        val yaw = atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return Triple(roll, pitch, yaw)
    }

    private fun quatMultiply(q1: DoubleArray, q2: DoubleArray): DoubleArray {
        return doubleArrayOf(
            q1[0]*q2[0] - q1[1]*q2[1] - q1[2]*q2[2] - q1[3]*q2[3],
            q1[0]*q2[1] + q1[1]*q2[0] + q1[2]*q2[3] - q1[3]*q2[2],
            q1[0]*q2[2] - q1[1]*q2[3] + q1[2]*q2[0] + q1[3]*q2[1],
            q1[0]*q2[3] + q1[1]*q2[2] - q1[2]*q2[1] + q1[3]*q2[0]
        )
    }

    private fun smallAngleQuat(dtheta: DoubleArray): DoubleArray {
        val angle = sqrt(dtheta[0]*dtheta[0] + dtheta[1]*dtheta[1] + dtheta[2]*dtheta[2])
        if (angle < 1e-12) {
            return normalizeQuat(doubleArrayOf(1.0, 0.5*dtheta[0], 0.5*dtheta[1], 0.5*dtheta[2]))
        }
        val half = 0.5 * angle
        val s = sin(half) / angle
        return normalizeQuat(doubleArrayOf(cos(half), dtheta[0]*s, dtheta[1]*s, dtheta[2]*s))
    }

    private fun normalizeQuat(q: DoubleArray): DoubleArray {
        val n = sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3])
        return doubleArrayOf(q[0]/n, q[1]/n, q[2]/n, q[3]/n)
    }
}
